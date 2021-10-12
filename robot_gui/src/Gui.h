#pragma once

#include <unistd.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <GL/glew.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <GL/glut.h>
#include <GL/freeglut_std.h>
#include <GL/freeglut_ext.h>
#include <Rigid.h>
#include <memory>
#include <robot_msgs/srv/robot_model.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <RobotInterface.h>

#if !defined(GLUT_WHEEL_UP)
#  define GLUT_WHEEL_UP   3
#  define GLUT_WHEEL_DOWN 4
#endif

namespace robot {

using namespace std::chrono_literals;

class Gui : public rclcpp::Node {
public:
    rclcpp::Client<robot_msgs::srv::RobotModel>::SharedPtr s_client;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr r_joints_sub;

//    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr r_joints_pub;

    Gui(const char * name, const char * robot, const rclcpp::NodeOptions &options) : Node(name,options) {
//        this->declare_parameter<std::string>("robot","defaultRobot");
//        std::string robot = get_parameter("robot").as_string();

//        this->declare_parameter<std::string>("model","defaultRobot");
//        std::string model = get_parameter("model").as_string();

//        this->declare_parameter<std::string>("joint_command","defaultRobot");
//        std::string joint_command = get_parameter("joint_command").as_string();

        std::string topic_robot_model = std::string("/") + robot + std::string("/model");
        std::string topic_robot_joint = std::string("/") + robot + std::string("/output/joint");
//        std::string topic_command_joint = joint_command + std::string("___input_joint");

        s_client = this->create_client<robot_msgs::srv::RobotModel>(topic_robot_model);

        auto request = std::make_shared<robot_msgs::srv::RobotModel::Request>();

        while (!s_client->wait_for_service(1s)) {
          if (!rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service. Exiting.");
            return;
          }
          RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service " +  topic_robot_model + " not available, waiting again...");
        }

        s_client->async_send_request(request,
        [=](rclcpp::Client<robot_msgs::srv::RobotModel>::SharedFuture future) {
            auto result = future.get();

            m_actualJoints.resize(result->theta.size());
            theta.resize(result->theta.size());
            alpha.resize(result->alpha.size());
            offset.resize(result->offset.size());
            length.resize(result->length.size());

            for (unsigned i=0;i<theta.size();i++) theta[i] = result->theta[i];
            for (unsigned i=0;i<alpha.size();i++) alpha[i] = result->alpha[i];
            for (unsigned i=0;i<offset.size();i++) offset[i] = result->offset[i];
            for (unsigned i=0;i<length.size();i++) length[i] = result->length[i];

            meshes.resize(result->meshes.size());
            for (unsigned i=0;i<result->meshes.size();i++) {
                robot::Gui::Mesh & mesh = meshes[i];
                mesh.position.resize(result->meshes[i].position.size());
                mesh.triangles.resize(result->meshes[i].triangles.size());

                for (unsigned j=0;j<mesh.position.size();j++) mesh.position[j] = result->meshes[i].position[j];
                for (unsigned j=0;j<mesh.triangles.size();j++) mesh.triangles[j] = result->meshes[i].triangles[j];
            }

            computeBBox();
        });

        r_joints_sub = this->create_subscription<std_msgs::msg::Float64MultiArray>(topic_robot_joint, 1,
        [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          m_actualJoints.resize(msg->data.size());
          for (unsigned i=0;i<msg->data.size();i++) m_actualJoints[i] = msg->data[i];
        });


//        for (unsigned i=0;i<m_actualJoints.size();i++) {
//            Rigid M1 = RobotInterface::getLinkTransformation(theta[i],alpha[i],offset[i],length[i],m_actualJoints[i]);

//        }



//        r_joints_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(topic_command_joint, 1);
    }

    void initVisual() {
        Eigen::Vector3d min = m_minBBox;// = box.getMinBBox();
        Eigen::Vector3d max = m_maxBBox;// = box.getMaxBBox();

        double simulation_size = (max-min).norm();
        Eigen::Vector3d simulation_center = (min + max) * 0.5f;

        m_light0_position = simulation_center + Eigen::Vector3d(0.0f,2.0f,0.0f)*simulation_size;
        m_light1_position = simulation_center + Eigen::Vector3d(3.0f,-0.5f,-1.0f)*simulation_size;

        Eigen::Vector4d light_ambient(0.2f, 0.2f, 0.2f, 1.0f);
        Eigen::Vector4d light0_color(0.75f, 0.75f, 0.9f, 1.0f);
        Eigen::Vector4d light1_color(0.4f, 0.4f ,0.4f ,1.0f);

        GLfloat    vzero[4] = {0, 0, 0, 0};
        GLfloat    vone[4] = {1, 1, 1, 1};

        GLfloat    light_ambient_ptr[4] = {(GLfloat) light_ambient[0],(GLfloat)  light_ambient[1],(GLfloat)  light_ambient[2],(GLfloat) light_ambient[3]};
        GLfloat    light0_color_ptr[4] = {(GLfloat) light0_color[0],(GLfloat)  light0_color[1],(GLfloat)  light0_color[2],(GLfloat) light0_color[3]};
        GLfloat    light0_position_ptr[4] = {(GLfloat) m_light0_position[0],(GLfloat)  m_light0_position[1],(GLfloat)  m_light0_position[2],(GLfloat) 1.0};

        GLfloat    light1_color_ptr[4] = {(GLfloat) light1_color[0],(GLfloat)  light1_color[1],(GLfloat)  light1_color[2],(GLfloat) light1_color[3]};
        GLfloat    light1_position_ptr[4] = {(GLfloat) m_light1_position[0],(GLfloat)  m_light1_position[1],(GLfloat)  m_light1_position[2],(GLfloat) 1.0};

        // Set light model
        glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, GL_FALSE);
        glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_FALSE);
        glLightModelfv(GL_LIGHT_MODEL_AMBIENT, light_ambient_ptr);

        // Setup 'light 0'
        glEnable(GL_LIGHT0);
        glLightfv(GL_LIGHT0, GL_AMBIENT, vzero);
        glLightfv(GL_LIGHT0, GL_DIFFUSE, light0_color_ptr);
        glLightfv(GL_LIGHT0, GL_SPECULAR, light0_color_ptr);
        glLightfv(GL_LIGHT0, GL_POSITION, light0_position_ptr);

        // Setup 'light 1'
        glEnable(GL_LIGHT1);
        glLightfv(GL_LIGHT1, GL_AMBIENT, vzero);
        glLightfv(GL_LIGHT1, GL_DIFFUSE, light1_color_ptr);
        glLightfv(GL_LIGHT1, GL_SPECULAR, light1_color_ptr);
        glLightfv(GL_LIGHT1, GL_POSITION, light1_position_ptr);

        // Enable color tracking
        glMaterialfv(GL_FRONT, GL_AMBIENT, vone);
        glMaterialfv(GL_FRONT, GL_DIFFUSE, vone);
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
        glEnable(GL_COLOR_MATERIAL);
        glShadeModel(GL_SMOOTH);

        // disable specular
        //glMaterialfv(GL_FRONT, GL_SPECULAR, vzero);
        glMaterialfv(GL_FRONT, GL_SPECULAR, vone);
        glMateriali(GL_FRONT, GL_SHININESS, 100);

        glEnableClientState(GL_VERTEX_ARRAY);
        //glDisableClientState(GL_NORMAL_ARRAY);

        m_camera_lookat = simulation_center;
        m_camera_lookat[2] += simulation_size*0.1f;
        m_camera_distance = simulation_size*1.2f;
        m_camera_direction = Eigen::Vector3d(1.0f,0.25f,1.0f);
        m_camera_direction.normalize();
        m_camera_position = simulation_center + m_camera_direction * m_camera_distance;

        glDepthFunc(GL_LEQUAL);
        glClearDepth(1);
        glEnable(GL_DEPTH_TEST);
        //glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST);
        glEnable(GL_LINE_SMOOTH);
        glEnable(GL_POINT_SMOOTH);

        // Enable color tracking
        glMaterialfv(GL_FRONT, GL_AMBIENT, vone);
        glMaterialfv(GL_FRONT, GL_DIFFUSE, vone);
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
        glEnable(GL_COLOR_MATERIAL);
        glShadeModel(GL_SMOOTH);

        // disable specular
        //glMaterialfv(GL_FRONT, GL_SPECULAR, vzero);
        glMaterialfv(GL_FRONT, GL_SPECULAR, vone);
        glMateriali(GL_FRONT, GL_SHININESS, 100);

        glEnableClientState(GL_VERTEX_ARRAY);
    }

    unsigned getWidth() {
        return m_window_width;
    }

    unsigned getHeight() {
        return m_window_height;
    }

    void rotateCamera(int dx,int dy) {
        Eigen::Vector3d vx = m_camera_direction.cross(Eigen::Vector3d(0,1,0));
        Eigen::Vector3d vy = vx.cross(m_camera_direction);
        vx.normalize();
        vy.normalize();
        m_camera_direction += (vx*dx + vy*dy)*0.005;
        m_camera_direction.normalize();
    }

    void translateCamera(int dx,int dy) {
        Eigen::Vector3d vx = m_camera_direction.cross(Eigen::Vector3d(0,1,0));
        Eigen::Vector3d vy = vx.cross(m_camera_direction);
        vx.normalize();
        vy.normalize();

        m_camera_lookat += (vx*dx + vy*dy)*(m_camera_distance*0.001);
    }

    void zoomCamera(int /*dx*/,int dy) {
        Eigen::Vector3d vx = m_camera_direction.cross(Eigen::Vector3d(0,1,0));
        Eigen::Vector3d vy = vx.cross(m_camera_direction);
        vx.normalize();
        vy.normalize();

        m_camera_distance *= pow(0.99,dy);
    }

    void motion(int x, int y) {
        int dx = x - m_mouse_x;
        int dy = y - m_mouse_y;

        m_mouse_x = x;
        m_mouse_y = y;

        if (m_camera_mode == 0) rotateCamera(dx,dy);
        else if (m_camera_mode == 1) translateCamera(dx,dy);
        else if (m_camera_mode == 2) zoomCamera(dx,dy);
    }


//    unsigned switcase = 0;
//    int mult_theta[6] = {0,0,0,5,5,5} ;
//    int mult_alpha[6] = {0,-5,0,5,-5,5} ;
////    int mult_offset[6] = {0,0,0,133,0,0} ;
////    int mult_length[6] = {0,0,133,0,0,0} ;


//    void doJob(char key, char c, int id, int inc) {
//        if (key == c) {
//            if (switcase == 0) mult_theta[id] += inc;
//            else if (switcase == 1) mult_alpha[id] += inc;
////            else if (switcase == 2) mult_offset[id] += inc;
////            else if (switcase == 3) mult_length[id] += inc;
//        }
//    }

    void keyboard(unsigned char key, int /*x*/, int /*y*/) {
//        if (key=='0' ) switcase = 0;
//        if (key=='1' ) switcase = 1;
//        if (key=='2' ) switcase = 2;
//        if (key=='3' ) switcase = 3;

//        doJob(key,'a',0,1);
//        doJob(key,'q',0,-1);

//        doJob(key,'z',1,1);
//        doJob(key,'s',1,-1);

//        doJob(key,'e',2,1);
//        doJob(key,'d',2,-1);

//        doJob(key,'r',3,1);
//        doJob(key,'f',3,-1);

//        doJob(key,'t',4,1);
//        doJob(key,'g',4,-1);

//        doJob(key,'y',5,1);
//        doJob(key,'h',5,-1);

//        if (switcase == 0) std::cout << "****CHANGE THETA****" << std::endl;
//        else if (switcase == 1) std::cout << "****CHANGE ALPHA****" << std::endl;

//        std::cout << "mult_theta = " << mult_theta[0] << " " << mult_theta[1] << " "<< mult_theta[2] << " "<< mult_theta[3] << " "<< mult_theta[4] << " "<< mult_theta[5] << std::endl;
//        std::cout << "mult_alpha = " << mult_alpha[0] << " " << mult_alpha[1] << " "<< mult_alpha[2] << " "<< mult_alpha[3] << " "<< mult_alpha[4] << " "<< mult_alpha[5] << std::endl;

//        for (unsigned i=0;i<6;i++) {
//            theta[i] = mult_theta[i] * M_PI/10.0;
//            alpha[i] = mult_alpha[i] * M_PI/10.0;
//        }




//        if (key>='1' && key<'1'+m_actualJoints.size()) {
//            std_msgs::msg::Float64MultiArray msgJoint;

//            msgJoint.data.resize(m_actualJoints.size());
//            for(unsigned i=0;i<m_actualJoints.size();i++) msgJoint.data[i]=m_actualJoints[i];
//            msgJoint.data[key-'1']-=0.2;

//            r_joints_pub->publish(msgJoint);
//        }

    }

    void special(int key, int /*x*/, int /*y*/) {
//        if (key>=GLUT_KEY_F1 && key<GLUT_KEY_F1+m_actualJoints.size()) {
//            std_msgs::msg::Float64MultiArray msgJoint;

//            msgJoint.data.resize(m_actualJoints.size());
//            for(unsigned i=0;i<m_actualJoints.size();i++) msgJoint.data[i]=m_actualJoints[i];
//            msgJoint.data[key-GLUT_KEY_F1]+=0.2;

//            r_joints_pub->publish(msgJoint);
//        }

    }

    void mouse(int button, int state, int x, int y) {
        m_camera_mode = -1;
        motion(x,y);

        switch(button)
        {
            case GLUT_LEFT_BUTTON :
                if (state == GLUT_DOWN) m_camera_mode = 0;
                break;
            case GLUT_RIGHT_BUTTON :
                if (state == GLUT_DOWN) m_camera_mode = 1;
                break;
            case GLUT_WHEEL_UP :
                zoomCamera(0,10);
                break;
            case GLUT_WHEEL_DOWN :
                zoomCamera(0,-10);
                break;
        }
    }

    void writeOpenGlMatrix(Rigid R, double * res) const {
      Eigen::Matrix3d M = R.orientation.toRotationMatrix();
      for (unsigned j=0;j<3;j++) {
          for (unsigned i=0;i<3;i++)
              res[i*4+j] = M(j,i);
      }

      res[3*4+0]=R.center(0);
      res[3*4+1]=R.center(1);
      res[3*4+2]=R.center(2);


      res[0*4+3]=0;
      res[1*4+3]=0;
      res[2*4+3]=0;
      res[3*4+3]=1;
    }

    void display() {
        double first_time = glutGet(GLUT_ELAPSED_TIME);

        glMatrixMode   ( GL_MODELVIEW );  // Select The Model View Matrix
        glLoadIdentity ( );               // Reset The Model View Matrix

        m_camera_position = m_camera_lookat + m_camera_direction * m_camera_distance;
        gluLookAt(m_camera_position[0], m_camera_position[1], m_camera_position[2],
                  m_camera_lookat[0], m_camera_lookat[1], m_camera_lookat[2],
                  0, 1, 0);

        GLfloat    light0_position_ptr[4] = {(GLfloat) m_light0_position[0],(GLfloat)  m_light0_position[1],(GLfloat)  m_light0_position[2],(GLfloat) 1.0};
        GLfloat    light1_position_ptr[4] = {(GLfloat) m_light1_position[0],(GLfloat)  m_light1_position[1],(GLfloat)  m_light1_position[2],(GLfloat) 1.0};


        glLightfv(GL_LIGHT0, GL_POSITION, light0_position_ptr);
        glLightfv(GL_LIGHT1, GL_POSITION, light1_position_ptr);

        glClear ( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );

//        m_robot->draw();


        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();

        glColor3f(1.0,1.0,1.0);

        auto drawMesh = [=](const std::vector<double> & X,std::vector<unsigned> & T) {
            glVertexPointer(3, GL_DOUBLE, 0, &X[0]);
            glDrawElements(GL_TRIANGLES, T.size(), GL_UNSIGNED_INT, &T[0]);
        };

        //  glDisable(GL_LIGHTING);
        glEnable(GL_LIGHTING);
//        glEnable(GL_CULL_FACE);

        drawMesh(meshes[0].position,meshes[0].triangles);
        for (unsigned i=0;i<m_actualJoints.size();i++) {
            Rigid M1 = RobotInterface::getLinkTransformation(theta[i],alpha[i],offset[i],length[i],m_actualJoints[i]);
//            Rigid M1 = RobotInterface::getLinkTransformation(theta[i],alpha[i],offset[i],length[i],0.1);

            double N[4][4];
            writeOpenGlMatrix(M1,(double*)N);
            glMultMatrixd((double*)N);

//            std::cout << "[";
//            for (unsigned k=0;k<4;k++) {
//                for (unsigned l=0;l<4;l++) {
//                    std::cout << N[k][l] << " ";
//                }
//                std::cout << ",";
//            }
//            std::cout << std::endl;

            drawMesh(meshes[i+1].position,meshes[i+1].triangles);
        }

        glDisable(GL_LIGHTING);
//        glDisable(GL_CULL_FACE);

        glPopMatrix();


        glDisable(GL_LIGHTING);
        glColor3f(1.0,0.0,1.0);
        glBegin(GL_LINES);
        glLineWidth(5);

//        const Eigen::Vector3d & min = s_robot->d_bbox.getValue().getMinBBox();
//        const Eigen::Vector3d & max = s_robot->d_bbox.getValue().getMaxBBox();
        Eigen::Vector3d min = m_minBBox;// = box.getMinBBox();
        Eigen::Vector3d max = m_maxBBox;// = box.getMaxBBox();

        glVertex3d(min[0],min[1],min[2]);
        glVertex3d(min[0],min[1],max[2]);

        glVertex3d(min[0],min[1],max[2]);
        glVertex3d(max[0],min[1],max[2]);

        glVertex3d(max[0],min[1],max[2]);
        glVertex3d(max[0],min[1],min[2]);

        glVertex3d(max[0],min[1],min[2]);
        glVertex3d(min[0],min[1],min[2]);


        glVertex3d(min[0],max[1],min[2]);
        glVertex3d(min[0],max[1],max[2]);

        glVertex3d(min[0],max[1],max[2]);
        glVertex3d(max[0],max[1],max[2]);

        glVertex3d(max[0],max[1],max[2]);
        glVertex3d(max[0],max[1],min[2]);

        glVertex3d(max[0],max[1],min[2]);
        glVertex3d(min[0],max[1],min[2]);


        glVertex3d(min[0],min[1],min[2]);
        glVertex3d(min[0],max[1],min[2]);

        glVertex3d(min[0],min[1],max[2]);
        glVertex3d(min[0],max[1],max[2]);

        glVertex3d(max[0],min[1],max[2]);
        glVertex3d(max[0],max[1],max[2]);

        glVertex3d(max[0],min[1],min[2]);
        glVertex3d(max[0],max[1],min[2]);


        glEnd();


        glutSwapBuffers();

        double ellapsed = glutGet(GLUT_ELAPSED_TIME) - first_time;

        const double FPS = 30;
        if (ellapsed < 1000000.0/FPS)
            usleep((1000000 - ellapsed)/FPS);

        glutPostRedisplay();
    }



    void reshape(int w, int h) {
//        DrawBBox box = m_robot->getDrawBBox();
        const Eigen::Vector3d min = m_minBBox;// = box.getMinBBox();
        const Eigen::Vector3d max = m_maxBBox;// = box.getMaxBBox();

        double simulation_size = (max-min).norm();

        m_window_width = w;
        m_window_height = h;

        glViewport(0, 0, w, h);
        glMatrixMode   ( GL_PROJECTION );  // Select The Projection Matrix
        glLoadIdentity ( );                // Reset The Projection Matrix
        gluPerspective ( 40, (GLdouble)w / (GLdouble)h, 0.001*simulation_size, 100.0*simulation_size );
        glMatrixMode   ( GL_MODELVIEW );  // Select The Model View Matrix
    }

    void computeBBox() {
        auto internalBBox = [=](const std::vector<double> & X, const Rigid & M1) {
            for (unsigned j=0;j<X.size();j+=3) {
                Eigen::Vector3d pos(X[j],X[j+1],X[j+2]);
                Eigen::Vector3d pos_robot_frame = M1.orientation * pos + M1.center;

                if (m_minBBox[0]>pos_robot_frame[0]) m_minBBox[0] = pos_robot_frame[0];
                if (m_minBBox[1]>pos_robot_frame[1]) m_minBBox[1] = pos_robot_frame[1];
                if (m_minBBox[2]>pos_robot_frame[2]) m_minBBox[2] = pos_robot_frame[2];

                if (m_maxBBox[0]<pos_robot_frame[0]) m_maxBBox[0] = pos_robot_frame[0];
                if (m_maxBBox[1]<pos_robot_frame[1]) m_maxBBox[1] = pos_robot_frame[1];
                if (m_maxBBox[2]<pos_robot_frame[2]) m_maxBBox[2] = pos_robot_frame[2];
            }
        };

        Rigid T;
        m_minBBox = Eigen::Vector3d(std::numeric_limits<double>::max(),std::numeric_limits<double>::max(),std::numeric_limits<double>::max());
        m_maxBBox = Eigen::Vector3d(std::numeric_limits<double>::min(),std::numeric_limits<double>::min(),std::numeric_limits<double>::min());
        internalBBox(meshes[0].position,T);
        for (unsigned i=0;i<m_actualJoints.size();i++) {
            Rigid M1 = RobotInterface::getLinkTransformation(theta[i],alpha[i],offset[i],length[i],m_actualJoints[i]);

            T.center = T.center + T.orientation * M1.center;
            T.orientation = T.orientation * M1.orientation;

            internalBBox(meshes[i+1].position,T);
        }
    }



private:
    Eigen::Vector3d m_camera_position;
    Eigen::Vector3d m_camera_lookat;
    Eigen::Vector3d m_camera_direction;
    double m_camera_distance;
    int m_mouse_x;
    int m_mouse_y;
    int m_camera_mode;
    int m_window_width = 800;
    int m_window_height = 600;
    Eigen::Vector3d m_light0_position;
    Eigen::Vector3d m_light1_position;

    struct Mesh {
        std::vector<double> position;
        std::vector<unsigned> triangles;
    };

    std::vector<double> theta;
    std::vector<double> alpha;
    std::vector<double> offset;
    std::vector<double> length;
    std::vector<Mesh> meshes;

    Eigen::VectorXd m_actualJoints;

    Eigen::Vector3d m_minBBox;
    Eigen::Vector3d m_maxBBox;

};

}
