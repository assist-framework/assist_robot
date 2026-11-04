#include <assist/robot/kinematics/IkSolver.h>

namespace assist::robot::ik {

int IkAnalyticClass = IkFactory::add<Analytic>("analytic");
int IkDlsClass = IkFactory::add<DampedLeastSquares>("dls");
int IkDlsFreeClass = IkFactory::add<DampedLeastSquaresFree>("dls_free");

}
