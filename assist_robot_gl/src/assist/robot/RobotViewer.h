#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <assist/robot/meshes/RobotDrawer.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/gl/visual/VisualModel.h>
#include <assist/gl/camera/AbsoluteCamera.h>
#include <assist/gl/visual/DrawTool.h>

#include <GL/gl.h>

#include <iostream>
#include <fstream>

namespace assist::robot::meshes {

class RobotViewer : public gl::VisualModel<RobotDrawer> {
public:


    Params<Vec4f> d_ambient;
    Params<Vec4f> d_diffuse;
    Params<Vec4f> d_specular;
    Params<Vec4f> d_emissive;
    Params<float> d_shininess;

    RobotViewer(RobotDrawer * r, BaseVisualModel * parent)
    : gl::VisualModel<RobotDrawer>(r,parent)
    , d_ambient(initParams(&d_ambient,Vec4f(0.1f,0.1f,0.1f,1.0f), "ambient","ambiant mtl"))
    , d_diffuse(initParams(&d_diffuse,Vec4f(0.8f,0.8f,0.8f,1.0f), "diffuse","diffuse mtl"))
    , d_specular(initParams(&d_specular,Vec4f(0.1f,0.1f,0.1f,1.0f), "specular","specular mtl"))
    , d_emissive(initParams(&d_emissive,Vec4f(0.1f,0.1f,0.1f,1.0f), "emissive","emissive mtl"))
    , d_shininess(initParams(&d_shininess,45.0f, "shininess","shininess mtl")) {
//		computeNormals();
    }

//    void internalBBox(gl::BoundingBox & res, unsigned meshId, const Rigid & M1) {
//        const double * X = MODEL_MESH::getMeshPositions(meshId);
//        unsigned szX = MODEL_MESH::getMeshPositionSize(meshId);

//        for (unsigned j=0;j<szX;j+=3) {
//            Vector3 pos(X[j],X[j+1],X[j+2]);
//            Vector3 pos_in_space = M1.getOrientation().rotate(pos) + M1.getCenter();
//            res.include(Vector3(pos_in_space[0],pos_in_space[1],pos_in_space[2]));
//        }
//    }

    void computeBBox(gl::BoundingBox & res) override {
        for (unsigned i=0;i<getThis()->mesh_size();i++) {
            const std::vector<Vec3d> & positions = getThis()->getPosition(i);
            for (unsigned j=0;j<positions.size();j++) {
                res.include(positions[j]);
            }
        }
    }


    void draw(const gl::DisplayFlag * /*c*/) override {
        RobotDrawer * object = getThis();

        computeNormals(object);
//		if(!object->isDataAvail()) return;
//        glPushAttrib(GL_ALL_ATTRIB_BITS);


//        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

//		glShadeModel(GL_SMOOTH);
//		glEnable(GL_NORMALIZE);
//		glEnable(GL_BLEND);
//		glEnable(GL_DEPTH_TEST);
//		glDepthMask(GL_TRUE);
//		glDepthFunc(GL_LEQUAL);//          glDisable(GL_LIGHTING);


//        glMatrixMode(GL_MODELVIEW);
//        glPushMatrix();

//        assist::gl::DrawTool::setMaterial(Vec4f(0.6,0.6,0.6,1.0),Vec4f(0,0,0,0),Vec4f(1,1,1,1),45.0f);
//        glLoadIdentity();

//		Rigid Base = object->getData().getBasePosition();
//		double N[4][4];
//		Base.writeOpenGlMatrix((double*)N);
//		glMultMatrixd((double*)N);
//		draw_mesh(0);
//        assist::gl::DrawTool::resetMaterial();

        glEnable(GL_LIGHTING);
//        glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);
//        glColor4f(1.0f, 1.0f, 1.0f, 1.0f);

        Vec4f ambient = d_ambient.getValue();
        Vec4f diffuse = d_diffuse.getValue();
        Vec4f specular = d_specular.getValue();
        Vec4f emissive = d_emissive.getValue();
        float shininess = d_shininess.getValue();

        glMaterialfv (GL_FRONT_AND_BACK, GL_AMBIENT, ambient.data());
        glMaterialfv (GL_FRONT_AND_BACK, GL_DIFFUSE, diffuse.data());
        glMaterialfv (GL_FRONT_AND_BACK, GL_SPECULAR, specular.data());
        glMaterialfv (GL_FRONT_AND_BACK, GL_EMISSION, emissive.data());
        glMaterialf (GL_FRONT_AND_BACK, GL_SHININESS, shininess);

//        glShadeModel(GL_SMOOTH);

//        glEnableClientState(GL_VERTEX_ARRAY);

//        glEnable(GL_NORMALIZE);
//        glEnable(GL_BLEND);
//        glEnable(GL_DEPTH_TEST);
//        glDepthMask(GL_TRUE);
//        glDepthFunc(GL_LEQUAL);

//        glEnableClientState(GL_VERTEX_ARRAY);
//        glEnableClientState(GL_NORMAL_ARRAY);

        for (unsigned i=0;i<object->mesh_size();i++) {
            const std::vector<Vec3d> & positions = object->getPosition(i);
            const std::vector<Vec3u> & triangles = object->getTriangles(i);
            const std::vector<Vec3d> & normals = m_normals[i];

//            Rigid M1 = object->getData().getLinkTransformation(i,object->getData().getJoints()[i]);

//			double N[4][4];
//			M1.writeOpenGlMatrix((double*)N);
//			glMultMatrixd((double*)N);

            glVertexPointer(3, GL_DOUBLE, 0, positions.data());
            glNormalPointer(GL_DOUBLE, 0, normals.data());
            glDrawElements(GL_TRIANGLES, triangles.size()*3, GL_UNSIGNED_INT, triangles.data());
    //		glScaled(1.0/scale,1.0/scale,1.0/scale);

//            for (unsigned int i = 0; i < positions.size(); i++) {
//                glBegin(GL_LINES);
//                glColor3f (1.0, 0, 0.0);
//                glVertex3dv(positions[i].data());
//                Vec3d p = positions[i] + normals[i]*0.01;
//                glVertex3dv(p.data());
//                glEnd();
//            }
        }

//        glDisableClientState(GL_VERTEX_ARRAY);
//        glDisableClientState(GL_NORMAL_ARRAY);
//        glDisable(GL_LIGHTING);
//        assist::gl::DrawTool::resetMaterial();


//        glPopMatrix();
//        glPopAttrib();




//        Rigid3d EEF = object->getData().directModel(object->getData().getJoints());
//        assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(1,0,0))*scale,0.05*scale*object->getData().p_scale.getValue(),Vec4f(1,0,0,1));
//        assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,1,0))*scale,0.05*scale*object->getData().p_scale.getValue(),Vec4f(0,1,0,1));
//        assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,0,1))*scale,0.05*scale*object->getData().p_scale.getValue(),Vec4f(0,0,1,1));


//        glDisable(GL_LIGHTING);
    }

//    void draw_mesh(const std::vector<Vec3d> & positions,const std::vector<Vec3u> & triangles) {
//        const double * position = MODEL_MESH::getMeshPositions(meshId);
//        unsigned ntriangles = MODEL_MESH::getMeshTriangleSize(meshId);
//        const unsigned * triangles = MODEL_MESH::getMeshTriangles(meshId);

//		double scale = this->getThis()->getData().p_scale.getValue();
//		glScaled(scale,scale,scale);
//		glEnable(GL_NORMALIZE);



//    }


    void computeNormals(RobotDrawer * object) {
        m_normals.resize(object->mesh_size());
        for (unsigned i=0;i<object->mesh_size();i++) {
            const std::vector<Vec3d> & positions = object->getPosition(i);
            const std::vector<Vec3u> & triangles = object->getTriangles(i);
            std::vector<Vec3d> & normals = m_normals[i];

            normals.clear();
            normals.resize(positions.size());

            for (unsigned triangleID=0;triangleID<triangles.size();triangleID++) {
                auto triangle = triangles[triangleID];

                const Vec3d & v1 = positions[triangle[0]];
                const Vec3d & v2 = positions[triangle[1]];
                const Vec3d & v3 = positions[triangle[2]];

                Vec3d n = cross(v2 - v1, v3 - v1);
                n.normalize();

                normals[triangles[triangleID][0]] += n;
                normals[triangles[triangleID][1]] += n;
                normals[triangles[triangleID][2]] += n;
            }

            for (unsigned i=0;i<normals.size();i++) {
                normals[i].normalize();
            }
        }
    }


//
//	void computeTangents()
//	{
//		if (!m_computeTangents.getValue() || !m_vtexcoords.getValue().size()) return;
//
//		const VecVisualTriangle& triangles = m_triangles.getValue();
//		const VecVisualQuad& quads = m_quads.getValue();
//		const VecCoord& vertices = getVertices();
//		const VecTexCoord& texcoords = m_vtexcoords.getValue();
//		const auto& normals = m_vnormals.getValue();
//
//		auto tangents = sofa::helper::getWriteOnlyAccessor(m_vtangents);
//		auto bitangents = sofa::helper::getWriteOnlyAccessor(m_vbitangents);
//
//		tangents.resize(vertices.size());
//		bitangents.resize(vertices.size());
//
//		for (unsigned i = 0; i < vertices.size(); i++)
//		{
//			tangents[i].clear();
//			bitangents[i].clear();
//		}
//		const bool fixMergedUVSeams = m_fixMergedUVSeams.getValue();
//		for (std::size_t i = 0; i < triangles.size() ; i++)
//		{
//			const Coord& v1 = vertices[triangles[i][0]];
//			const Coord& v2 = vertices[triangles[i][1]];
//			const Coord& v3 = vertices[triangles[i][2]];
//			const TexCoord& t1 = texcoords[triangles[i][0]];
//			TexCoord t2 = texcoords[triangles[i][1]];
//			TexCoord t3 = texcoords[triangles[i][2]];
//			if (fixMergedUVSeams)
//			{
//				for (Size j=0; j<TexCoord::size(); ++j)
//				{
//					t2[j] += helper::rnear(t1[j]-t2[j]);
//					t3[j] += helper::rnear(t1[j]-t3[j]);
//				}
//			}
//			const Coord t = computeTangent(v1, v2, v3, t1, t2, t3);
//			const Coord b = computeBitangent(v1, v2, v3, t1, t2, t3);
//
//			tangents[triangles[i][0]] += t;
//			tangents[triangles[i][1]] += t;
//			tangents[triangles[i][2]] += t;
//			bitangents[triangles[i][0]] += b;
//			bitangents[triangles[i][1]] += b;
//			bitangents[triangles[i][2]] += b;
//		}
//		for (std::size_t i = 0; i < vertices.size(); i++)
//		{
//			const Coord& n = normals[i];
//			Coord& t = tangents[i];
//			Coord& b = bitangents[i];
//
//			b = sofa::type::cross(n, t.normalized());
//			t = sofa::type::cross(b, n);
//		}
//
//	}

public:
    std::vector<std::vector<Vec3d> > m_normals;
//	std::vector<Vec3d> m_tangeants;



};

}
