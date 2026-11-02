#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <mutex>
#include <vector>

namespace assist::robot::calibration {

/*!
* \class PivotCalibration
* \brief Position of the tip of a tool from the poses of the tool turning around its tip (pivot calibration)
*
* The tip is put in a fixed rigid hole, and the tool is turned in all directions around it while `record` is true.
* For each recorded pose (R_i, p_i), the tip is at the same point c: R_i t + p_i = c. When `record` becomes false,
* the least squares solution gives t (offset from the pose to the tip, in the frame of the tool) and c (the pivot
* point). Poses with a large residual are rejected and the solution is computed again.
*
* Option `tip_axis` (non zero): the tip is constrained on this axis of the frame of the tool, t = L * axis, and only
* the distance L is computed. Much less sensitive to errors of orientation of the device (Touch: the orientation of
* the gimbal is measured by potentiometers, a few degrees of error give millimeters at the tip).
*
* Quality: `rms`, `maxError` (residuals of the poses). The successful calibrations are kept in a history:
* `meanTipOffset` and `runsSpread` (distance of the tips of the runs to their mean, i.e. the real repeatability);
* `use_mean` sends the mean of the history on `tipOffset`, `clear_history` empties it.
*
* `tipOffset` is the rigid (t, no rotation) to multiply on the right of the pose (RigidProduct: in_A = pose,
* in_B = tipOffset) to get the pose of the tip. t is in the units of the pose: `units_per_mm` converts the results
* printed and the residual to mm (Touch: scale / 300).
*/
class PivotCalibration : public core::SimpleTaskNode
                       , public core::TaskInput_OnModification {
public:
    core::DataLinkIn<Rigid> l_pose;
    core::DataLinkIn<bool> l_record;

    core::Params<double> p_minAngle;
    core::Params<double> p_minSpread;
    core::Params<double> p_unitsPerMm;
    core::Params<Vec3d> p_tipAxis;
    core::Params<bool> p_useMean;
    core::Params<bool> p_clearHistory;

    core::DataOut<Rigid> d_tipOffset;
    core::DataOut<Vec3d> d_pivotPoint;
    core::DataOut<double> d_rms;
    core::DataOut<int> d_samples;
    core::DataOut<double> d_maxError;
    core::DataOut<Rigid> d_meanTipOffset;
    core::DataOut<int> d_runs;
    core::DataOut<double> d_runsSpread;

    PivotCalibration()
    : l_pose(_init("pose", "Pose of the tool (for instance Touch.end_effector)"))
    , l_record(_init("record", "True: record the poses while turning the tool around its tip; false: compute"))
    , p_minAngle(_init(1.0, "min_angle", "A pose is recorded if its orientation differs by this angle from the previous one (deg)"))
    , p_minSpread(_init(20.0, "min_spread", "Computation refused if the orientations do not spread over this angle (deg)"))
    , p_unitsPerMm(_init(1.0, "units_per_mm", "Units of the pose per mm, for the results in mm (world of Assist in cm: 0.1)"))
    , p_tipAxis(_init(Vec3d(0, 0, 0), "tip_axis", "Axis of the tool (in its frame) holding the tip, only the distance is computed; 0 0 0 = free tip"))
    , p_useMean(_init(false, "use_mean", "tipOffset = mean of the calibrations of the history instead of the last one"))
    , p_clearHistory(_init(false, "clear_history", "Set to true to empty the history of the calibrations"))
    , d_tipOffset(_init(Rigid(Vec3d(0, 0, 0), Quat(0, 0, 0, 1)), "tipOffset", "Offset from the pose to the tip (RigidProduct: pose x tipOffset = tip)"))
    , d_pivotPoint(_init(Vec3d(0, 0, 0), "pivotPoint", "Position of the fixed point (the hole), in the frame of the poses"))
    , d_rms(_init(-1.0, "rms", "Residual of the calibration (mm), -1 if not computed"))
    , d_samples(_init(0, "samples", "Number of poses used by the last calibration"))
    , d_maxError(_init(-1.0, "maxError", "Largest residual of the poses of the last calibration (mm)"))
    , d_meanTipOffset(_init(Rigid(Vec3d(0, 0, 0), Quat(0, 0, 0, 1)), "meanTipOffset", "Mean of the tip offsets of the calibrations in the history"))
    , d_runs(_init(0, "runs", "Number of calibrations in the history"))
    , d_runsSpread(_init(-1.0, "runsSpread", "Repeatability: RMS distance of the tips of the calibrations to their mean (mm)"))
    {
        p_clearHistory.add_callback([this]() {
            if (!p_clearHistory.getValue()) return;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_history.clear();
            }
            std::cout << "[PivotCalibration] History cleared" << std::endl;
            d_runs.setValue(0);
            d_runsSpread.setValue(-1.0);
            p_clearHistory.setValue(false);
        });
        addInputModification({&l_pose, &l_record});
    }

protected:
    // pose or record modified (in the thread of the block that writes them, for instance the haptic thread)
    void on_modification(core::TaskEvent_Modification *) override {
        const bool record = l_record.isConnected() && l_record.getValue();

        if (record && l_pose.isConnected()) {
            const Rigid & pose = l_pose.getValue();
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_recording) {
                m_samples.clear();
                std::cout << "[PivotCalibration] Recording: turn the tool around its tip in all directions" << std::endl;
            }
            m_recording = true;
            const double minAngle = p_minAngle.getValue() * M_PI / 180.0;
            if (m_samples.empty() || angle(m_samples.back().getOrientation(), pose.getOrientation()) >= minAngle)
                m_samples.push_back(pose);
            return;
        }

        std::vector<Rigid> samples;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_recording) return;
            m_recording = false;
            samples.swap(m_samples);
        }
        compute(samples);
    }

private:
    std::mutex m_mutex;
    std::vector<Rigid> m_samples;
    std::vector<Vec3d> m_history;     // tip offsets of the successful calibrations (units of the pose)
    bool m_recording = false;

    static double angle(const Quat & a, const Quat & b) {
        Quat d = b * a.inverse();
        d.normalize();
        return d.quatToRotationVector().norm();
    }

    // least squares on [R_i  -I] [t; c] = -p_i (free tip), or [R_i a  -I] [L; c] = -p_i (tip on the axis a)
    static bool solve(const std::vector<Rigid> & samples, const Vec3d & axis, Vec3d & t, Vec3d & c) {
        const int n = samples.size();
        const bool onAxis = axis.norm() > 1e-9;
        const Vec3d a = onAxis ? axis / axis.norm() : axis;
        const int nt = onAxis ? 1 : 3;
        Eigen::MatrixXd A(3 * n, nt + 3);
        Eigen::VectorXd b(3 * n);
        for (int i = 0; i < n; i++) {
            const Quat & q = samples[i].getOrientation();
            const Vec3d cols[3] = {q.rotate(Vec3d(1, 0, 0)), q.rotate(Vec3d(0, 1, 0)), q.rotate(Vec3d(0, 0, 1))};
            const Vec3d ra = q.rotate(a);
            const Vec3d & p = samples[i].getCenter();
            for (int r = 0; r < 3; r++) {
                if (onAxis) A(3 * i + r, 0) = ra[r];
                else for (int k = 0; k < 3; k++) A(3 * i + r, k) = cols[k][r];
                for (int k = 0; k < 3; k++) A(3 * i + r, nt + k) = (r == k) ? -1.0 : 0.0;
                b(3 * i + r) = -p[r];
            }
        }
        const Eigen::VectorXd x = A.colPivHouseholderQr().solve(b);
        if (!x.allFinite()) return false;
        t = onAxis ? a * x(0) : Vec3d(x(0), x(1), x(2));
        c = Vec3d(x(nt), x(nt + 1), x(nt + 2));

        return true;
    }

    static double residual(const Rigid & s, const Vec3d & t, const Vec3d & c) {
        return (s.getOrientation().rotate(t) + s.getCenter() - c).norm();
    }

    void compute(std::vector<Rigid> samples) {
        const double unitsPerMm = p_unitsPerMm.getValue() > 0.0 ? p_unitsPerMm.getValue() : 1.0;

        // the orientations must spread enough, otherwise t is badly determined
        double spread = 0.0;
        for (const auto & s : samples) spread = std::max(spread, angle(samples.front().getOrientation(), s.getOrientation()));
        spread *= 180.0 / M_PI;
        if (samples.size() < 20 || spread < p_minSpread.getValue()) {
            std::cerr << "[PivotCalibration] Refused: " << samples.size() << " poses spread over " << spread
                      << " deg (at least 20 poses over " << p_minSpread.getValue() << " deg). Turn the tool more" << std::endl;
            return;
        }

        const Vec3d axis = p_tipAxis.getValue();
        Vec3d t, c;
        if (!solve(samples, axis, t, c)) {
            std::cerr << "[PivotCalibration] Refused: no solution" << std::endl;
            return;
        }

        const size_t recorded = samples.size();

        // rejection of the poses with a large residual (tip slipping in the hole), then computed again
        double rms = 0.0;
        for (const auto & s : samples) rms += std::pow(residual(s, t, c), 2);
        rms = std::sqrt(rms / samples.size());
        std::vector<Rigid> kept;
        for (const auto & s : samples) if (residual(s, t, c) <= 3.0 * rms) kept.push_back(s);
        if (kept.size() >= 20 && kept.size() < samples.size() && solve(kept, axis, t, c)) samples.swap(kept);
        rms = 0.0;
        for (const auto & s : samples) rms += std::pow(residual(s, t, c), 2);
        rms = std::sqrt(rms / samples.size());

        const size_t rejected = recorded - samples.size();

        double maxError = 0.0;
        for (const auto & s : samples) maxError = std::max(maxError, residual(s, t, c) / unitsPerMm);

        // history of the calibrations: mean and repeatability
        Vec3d mean(0, 0, 0);
        double runsSpread = -1.0;
        size_t runs = 0;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_history.push_back(t);
            runs = m_history.size();
            for (const auto & h : m_history) mean += h;
            mean /= (double) runs;
            if (runs >= 2) {
                runsSpread = 0.0;
                for (const auto & h : m_history) runsSpread += (h - mean).norm2();
                runsSpread = std::sqrt(runsSpread / runs) / unitsPerMm;
            }
        }

        d_tipOffset.setValue(Rigid(p_useMean.getValue() ? mean : t, Quat(0, 0, 0, 1)));
        d_pivotPoint.setValue(c);
        d_rms.setValue(rms / unitsPerMm);
        d_samples.setValue(samples.size());
        d_maxError.setValue(maxError);
        d_meanTipOffset.setValue(Rigid(mean, Quat(0, 0, 0, 1)));
        d_runs.setValue(runs);
        d_runsSpread.setValue(runsSpread);

        const Vec3d tMm = t / unitsPerMm, mMm = mean / unitsPerMm;
        std::cout << "[PivotCalibration] " << (axis.norm() > 1e-9 ? "tip on the axis, " : "free tip, ")
                  << samples.size() << " poses (" << rejected << " rejected) over " << spread << " deg" << std::endl
                  << "    tip offset (" << tMm[0] << ", " << tMm[1] << ", " << tMm[2] << ") mm, length " << tMm.norm() << " mm" << std::endl
                  << "    residuals: rms " << rms / unitsPerMm << " mm, max " << maxError << " mm" << std::endl
                  << "    history: " << runs << " calibration(s), mean (" << mMm[0] << ", " << mMm[1] << ", " << mMm[2]
                  << ") mm, length " << mMm.norm() << " mm";
        if (runsSpread >= 0.0) std::cout << ", repeatability " << runsSpread << " mm";
        std::cout << (p_useMean.getValue() ? " (tipOffset = mean)" : "") << std::endl;
    }
};

} // namespace assist::robot::calibration
