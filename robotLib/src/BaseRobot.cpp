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

    robot->m_translationError = 0.001;
    robot->m_rotationError = 0.0001;
    robot->m_dx = 0.001;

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
        if( std::getline(is_line, value) )
            auto it = robot->m_data.find(key);

//            if (it != robot->m_data.cend()) it->second->read(value);
//            else std::cerr << "Param " << key << " does not exists" << std::endl;
      }
    }

    in.close();

    return robot;


//    void setup(std::string path) {
//      m_actualJoints.resize(6);
//      for (unsigned i=0;i<m_actualJoints.size();i++) m_actualJoints[i]=0.0;

//      std::cout << inverseModel(Eigen::Vector3d(289.204,-3.56219,500),Eigen::Quaterniond(0.0581006,-0.0769437,0.995339,-0.0021644)) << std::endl;

//      std::string path = "/home/hadrien/travail/ros2_robot/mrv1a/obj/";
//      //To Sort filenames
//      std::set<std::filesystem::path> sorted_by_name;
//      for (auto &entry : std::filesystem::directory_iterator(path))
//        sorted_by_name.insert(entry.path());

//      for (const auto & entry : sorted_by_name) {
//          std::cout << entry << std::endl;
//          std::shared_ptr<BaseMesh> mesh = BaseMesh::load(entry);
//          if (mesh != NULL) m_meshes.push_back(mesh);
//      }


//      Gui::openGui(this);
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
