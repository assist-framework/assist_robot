#pragma once

#include <assist/robot/ur/UrRobot.h>
#include <assist/robot/meshes/UR3ERobotMesh.h>
#include <assist/robot/models/UR3E_ICube_Robot.h>
#include <assist/gl/visual/VisualModel.h>
#include <assist/core/type/Mat.h>

#include <GL/gl.h>

#include <vector>

namespace assist::robot::ur {

/*!
* \brief 3D model of a UrRobot block, created automatically in the OpenGL views (like the Geomagic Touch)
*
* Draws the UR3e meshes placed by the calibrated model of the ICube UR3e with the joints measured by the block, in
* the frame of end_effector (base_position, base_orientation, scale of the block), and the frame of the tool.
*/
class UrRobotViewer : public gl::VisualModel<UrRobot> {
public:
    Params<Vec4f> d_ambient;
    Params<Vec4f> d_diffuse;
    Params<Vec4f> d_specular;
    Params<Vec4f> d_emissive;
    Params<float> d_shininess;
    Params<double> d_frameSize;

    UrRobotViewer(UrRobot * r)
    : gl::VisualModel<UrRobot>(r)
    , d_ambient(_init(Vec4f(0.1f,0.1f,0.1f,1.0f), "ambient","ambiant mtl"))
    , d_diffuse(_init(Vec4f(0.6f,0.7f,0.8f,1.0f), "diffuse","diffuse mtl"))
    , d_specular(_init(Vec4f(0.1f,0.1f,0.1f,1.0f), "specular","specular mtl"))
    , d_emissive(_init(Vec4f(0.1f,0.1f,0.1f,1.0f), "emissive","emissive mtl"))
    , d_shininess(_init(45.0f, "shininess","shininess mtl"))
    , d_frameSize(_init(60.0, "frame_size", "Length of the axes of the tool frame (mm, 0 = hidden)"))
    {
        computeNormals();
    }

    void computeBBox(gl::BoundingBox & res) override {
        // reach of the UR3e (about 500 mm) around its base
        UrRobot * robot = getThis();
        const double s = robot->get_world_scale();
        for (int x = -1; x <= 1; x += 2) for (int y = -1; y <= 1; y += 2) for (int z = -1; z <= 1; z += 2) {
            const Vec3d corner(550.0 * x, 550.0 * y, z < 0 ? -100.0 : 700.0);
            res.include(robot->get_world_base_orientation().rotate(s * corner) + robot->get_world_base_position());
        }
    }

    void draw(gl::VisualFlags * ) override {
        UrRobot * robot = getThis();
        const UrRobotShared::Status state = robot->getDisplayState();

        glEnable(GL_LIGHTING);
        Vec4f ambient = d_ambient.getValue(), diffuse = d_diffuse.getValue(), specular = d_specular.getValue(),
              emissive = d_emissive.getValue();
        float shininess = d_shininess.getValue();
        glMaterialfv (GL_FRONT_AND_BACK, GL_AMBIENT, ambient.data());
        glMaterialfv (GL_FRONT_AND_BACK, GL_DIFFUSE, diffuse.data());
        glMaterialfv (GL_FRONT_AND_BACK, GL_SPECULAR, specular.data());
        glMaterialfv (GL_FRONT_AND_BACK, GL_EMISSION, emissive.data());
        glMaterialf (GL_FRONT_AND_BACK, GL_SHININESS, shininess);

        glPushMatrix();
        // frame of end_effector (Haptic): world = base_position + base_orientation * (scale * p)
        const double s = robot->get_world_scale();
        core::Mat<4,4, GLdouble> M;
        robot->get_world_base_orientation().writeOpenGlMatrix((double*) M.ptr());
        M[3][0] = robot->get_world_base_position()[0];
        M[3][1] = robot->get_world_base_position()[1];
        M[3][2] = robot->get_world_base_position()[2];
        glMultMatrixd((double*) M.ptr());
        glScaled(s, s, s);

        // robot base frame (mm): mesh i is attached after the links 0 .. i-1
        glPushMatrix();
        for (unsigned i = 0; i < m_meshes.size(); i++) {
            glVertexPointer(3, GL_DOUBLE, 0, m_meshes.getPositions(i));
            glNormalPointer(GL_DOUBLE, 0, m_normals[i].data());
            glDrawElements(GL_TRIANGLES, m_meshes.getNbTriangles(i), GL_UNSIGNED_INT, m_meshes.getTriangles(i));

            if (i >= m_model.size()) continue;
            core::Mat<4,4, GLdouble> L;
            m_model.getLinkTransformation(i, state.q[i]).writeOpenGlMatrix((double*) L.ptr());
            glMultMatrixd((double*) L.ptr());
        }
        glPopMatrix();

        // tool frame measured by the robot (x red, y green, z blue)
        const double size = d_frameSize.getValue();
        if (state.rtdeConnected && size > 0.0) {
            const Vec3d c = state.tcp.getCenter();
            const Quat & o = state.tcp.getOrientation();
            glDisable(GL_LIGHTING);
            glLineWidth(2);
            glBegin(GL_LINES);
            const Vec3d axes[3] = {o.rotate(Vec3d(size, 0, 0)), o.rotate(Vec3d(0, size, 0)), o.rotate(Vec3d(0, 0, size))};
            for (unsigned a = 0; a < 3; a++) {
                glColor3d(a == 0, a == 1, a == 2);
                glVertex3d(c[0], c[1], c[2]);
                glVertex3d(c[0] + axes[a][0], c[1] + axes[a][1], c[2] + axes[a][2]);
            }
            glEnd();
            glEnable(GL_LIGHTING);
        }

        glPopMatrix();
    }

private:
    meshes::UR3ERobotMesh m_meshes;
    models::UR3E_ICube_RobotModel m_model;
    std::vector<std::vector<Vec3d>> m_normals;

    // the meshes are static in their link frame: normals computed once
    void computeNormals() {
        m_normals.resize(m_meshes.size());
        for (unsigned i = 0; i < m_meshes.size(); i++) {
            const double * pos = m_meshes.getPositions(i);
            const unsigned * tri = m_meshes.getTriangles(i);
            std::vector<Vec3d> & normals = m_normals[i];
            normals.assign(m_meshes.getNbPositions(i) / 3, Vec3d(0, 0, 0));
            for (unsigned t = 0; t + 2 < m_meshes.getNbTriangles(i); t += 3) {
                const Vec3d v1(pos + 3 * tri[t]), v2(pos + 3 * tri[t + 1]), v3(pos + 3 * tri[t + 2]);
                Vec3d n = cross(v2 - v1, v3 - v1);
                n.normalize();
                normals[tri[t]] += n;
                normals[tri[t + 1]] += n;
                normals[tri[t + 2]] += n;
            }
            for (auto & n : normals) n.normalize();
        }
    }
};

} // namespace assist::robot::ur
