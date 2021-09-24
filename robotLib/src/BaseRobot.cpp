#include <BaseRobot.h>
#include <GL/glew.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <GL/glut.h>
#include <GL/freeglut_std.h>
#include <GL/freeglut_ext.h>
#include <iostream>
#include <fstream>
#include <map>
#include <sstream>

namespace robot {

std::shared_ptr<BaseRobot> BaseRobot::create(std::string filename) {
    std::shared_ptr<BaseRobot> robot = std::make_shared<BaseRobot>();

    std::ifstream in(filename);
    if (!in) {
        std::cerr << "Cannot open file " << filename << std::endl;
        return NULL;
    }

    std::string line;
    while( std::getline(in, line) ) {
      std::istringstream is_line(line);
      std::string key;

      if( std::getline(is_line, key, '=') ) {
        std::string value;
        if( std::getline(is_line, value) ) {
            std::stringstream trimmer;
            trimmer << key;

            std::string key_trim;
            trimmer >> key_trim;

            auto it = robot->m_data.find(key_trim);

            if (it != robot->m_data.cend()) it->second->read(value);
            else std::cerr << "Data " << key_trim << " does not exists" << std::endl;
        }
      }
    }

    in.close();


    if (robot->d_njoints.getValue()!=robot->d_theta.getValue().size()) {
        std::cerr << "theta is not consistent with the number of joint" << std::endl;
        return NULL;
    }

    if (robot->d_njoints.getValue()!=robot->d_length.getValue().size()) {
        std::cerr << "length is not consistent with the number of joint" << std::endl;
        return NULL;
    }

    robot->m_actualJoints.resize(robot->d_njoints.getValue());
    for (unsigned i=0;i<robot->d_njoints.getValue();i++) robot->m_actualJoints[i] = 0.0;

    if (! robot->d_obj.getValue().empty()) {
      std::string path = robot->d_obj.getValue();

      //To Sort filenames
      std::set<std::filesystem::path> sorted_by_name;
      for (auto &entry : std::filesystem::directory_iterator(path))
        sorted_by_name.insert(entry.path());

      for (const auto & entry : sorted_by_name) {
          std::shared_ptr<BaseMesh> mesh = BaseMesh::load(entry);
          if (mesh != NULL) robot->m_meshes.push_back(mesh);
      }
    }

    robot->move(Eigen::Vector3d(289.204,-3.56219,500),Eigen::Quaterniond(-0.0581006, 0.0769437, -0.995339, 0.00216436 ));

    return robot;


//    void setup(std::string path) {
//      m_actualJoints.resize(6);
//      for (unsigned i=0;i<m_actualJoints.size();i++) m_actualJoints[i]=0.0;

//      std::cout << inverseModel(Eigen::Vector3d(289.204,-3.56219,500),Eigen::Quaterniond(0.0581006,-0.0769437,0.995339,-0.0021644)) << std::endl;





//    }


//    return true;
}

void BaseRobot::draw() {
  double N[4][4];
  glMatrixMode(GL_MODELVIEW);

  glPushMatrix();

  m_meshes[0]->draw();

  for (unsigned i=1;i<m_meshes.size();i++) {
//    glColor3f(0.5 + 0.5/(double)i , 0.5 + 0.5/(double)i, 0.5 + 0.0/(double)i);
    glColor3f(1.0,1.0,1.0);

    Rigid M1 = getLinkTransformation(i - 1, m_actualJoints[i - 1]);
    M1.writeOpenGlMatrix((double*)N);

    glMultMatrixd((double*)N);

    m_meshes[i]->draw();
  }

  glPopMatrix();
}


}
