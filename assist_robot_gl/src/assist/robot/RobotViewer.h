#pragma once




#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <assist/robot/RobotDrawer.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/gl/visual/VisualModel.h>
#include <assist/gl/camera/AbsoluteCamera.h>
#include <assist/gl/visual/DrawTool.h>
#include <GL/gl.h>



#include <iostream>
#include <fstream>

#include <assist/robot/robots/IIWARobot.h>
#include <assist/robot/robots/iiwa.h>

namespace assist::robot {

template<class ROBOT,class MODEL_MESH>
class RobotViewer : public gl::VisualModel<RobotDrawer<ROBOT, MODEL_MESH> > {
public:
    typedef typename ROBOT::MODEL MODEL;

    typedef core::Vec<MODEL::size(),double> Joint;
    typedef core::Vec<6,bool> TargetDof;
    typedef core::Vec<MODEL::size(),bool> JointDof;

    RobotViewer()
	{
		computeNormals();
//		computeTangeants();
	}

    void internalBBox(gl::BoundingBox & res, unsigned meshId, const Rigid & M1) {
        const double * X = MODEL_MESH::getMeshPositions(meshId);
        unsigned szX = MODEL_MESH::getMeshPositionSize(meshId);

        for (unsigned j=0;j<szX;j+=3) {
            Vector3 pos(X[j],X[j+1],X[j+2]);
            Vector3 pos_in_space = M1.getOrientation().rotate(pos) + M1.getCenter();
            res.include(Vector3(pos_in_space[0],pos_in_space[1],pos_in_space[2]));
        }
    }
    virtual void computeBBox(RobotDrawer<ROBOT, MODEL_MESH> * object, gl::BoundingBox & bbox)
    {
		if(!object->isDataAvail()) return;

		Rigid T = object->getData().getBasePosition();
		internalBBox(bbox,0,T);

		if(!object->isDataAvail()) return;
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = object->getData().getLinkTransformation(i,object->getData().getJoints()[i]);

            T = T * M1;

            internalBBox(bbox,i+1,T);
        }
    }


    virtual void draw(RobotDrawer<ROBOT, MODEL_MESH> * object,gl::BaseCamera * /*c*/) override {

		if(!object->isDataAvail()) return;
		glPushAttrib(GL_ALL_ATTRIB_BITS);


		glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

		glShadeModel(GL_SMOOTH);
		glEnableClientState(GL_VERTEX_ARRAY);
		glEnable(GL_NORMALIZE);
		glEnable(GL_BLEND);
		glEnable(GL_DEPTH_TEST);
		glDepthMask(GL_TRUE);
		glDepthFunc(GL_LEQUAL);//          glDisable(GL_LIGHTING);


		glMatrixMode(GL_MODELVIEW);
		glPushMatrix();

		assist::gl::DrawTool::setMaterial(Vec4f(0.6,0.6,0.6,1.0),Vec4f(0,0,0,0),Vec4f(1,1,1,1),45.0f);
//		glLoadIdentity();

		Rigid Base = object->getData().getBasePosition();
		double N[4][4];
		Base.writeOpenGlMatrix((double*)N);
		glMultMatrixd((double*)N);
		draw_mesh(0);
//        assist::gl::DrawTool::resetMaterial();

        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = object->getData().getLinkTransformation(i,object->getData().getJoints()[i]);

			double N[4][4];
			M1.writeOpenGlMatrix((double*)N);
			glMultMatrixd((double*)N);

            draw_mesh(i+1);
		}
//		assist::gl::DrawTool::resetMaterial();


        glPopMatrix();
		glPopAttrib();




//        Rigid3d EEF = object->getData().directModel(object->getData().getJoints());
//        assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(1,0,0))*scale,0.05*scale*object->getData().p_scale.getValue(),Vec4f(1,0,0,1));
//        assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,1,0))*scale,0.05*scale*object->getData().p_scale.getValue(),Vec4f(0,1,0,1));
//        assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,0,1))*scale,0.05*scale*object->getData().p_scale.getValue(),Vec4f(0,0,1,1));


//        glDisable(GL_LIGHTING);
    }

    void draw_mesh(unsigned meshId) {
        const double * position = MODEL_MESH::getMeshPositions(meshId);
        unsigned ntriangles = MODEL_MESH::getMeshTriangleSize(meshId);
        const unsigned * triangles = MODEL_MESH::getMeshTriangles(meshId);

		double scale = this->getThis()->getData().p_scale.getValue();
		glScaled(scale,scale,scale);
//		glEnable(GL_NORMALIZE);

		glVertexPointer(3, GL_DOUBLE, 0, position);
		glNormalPointer(GL_DOUBLE, 0, reinterpret_cast<void*>(m_normals.data()));
		glDrawElements(GL_TRIANGLES, ntriangles, GL_UNSIGNED_INT, triangles);
		glScaled(1.0/scale,1.0/scale,1.0/scale);

    }


	void computeNormals()
	{

		for (unsigned meshId=0;meshId<=MODEL::size();++meshId)
		{
			const double * position = MODEL_MESH::getMeshPositions(meshId);
			const std::size_t nbn = MODEL_MESH::getMeshPositionSize(meshId);
			unsigned ntriangles = MODEL_MESH::getMeshTriangleSize(meshId);
			const unsigned * triangles = MODEL_MESH::getMeshTriangles(meshId);


            m_normals.clear();
			m_normals.resize(nbn);
//            std::memset(m_normals.data(), 0, sizeof(m_normals[0]) * nbn); // bulk reset with zeros

			for (unsigned triangleID=0;triangleID<ntriangles/3;++triangleID)
			{
				const Vec3d v1 = Vec3d(position[triangles[triangleID * 3 + 0] * 3 + 0]
									  ,position[triangles[triangleID * 3 + 0] * 3 + 1]
									  ,position[triangles[triangleID * 3 + 0] * 3 + 2]);
				const Vec3d v2 = Vec3d(position[triangles[triangleID * 3 + 1] * 3 + 0]
									  ,position[triangles[triangleID * 3 + 1] * 3 + 1]
									  ,position[triangles[triangleID * 3 + 1] * 3 + 2]);
				const Vec3d v3 = Vec3d(position[triangles[triangleID * 3 + 2] * 3 + 0]
									  ,position[triangles[triangleID * 3 + 2] * 3 + 1]
									  ,position[triangles[triangleID * 3 + 2] * 3 + 2]);

				const Vec3d n = cross(v2 - v1, v3 - v1);

				m_normals[triangles[triangleID * 3 + 0]] += n;
				m_normals[triangles[triangleID * 3 + 1]] += n;
				m_normals[triangles[triangleID * 3 + 2]] += n;
			}

			for (auto &normal: m_normals)
			{
				normal.normalize();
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



    virtual void computeBBox(assist::gl::BoundingBox & bbox) override {
        computeBBox(this->getThis(),bbox);
    }

    virtual void draw(gl::BaseCamera * c) override { draw(this->getThis(),c); }


public:
	std::vector<Vec3d> m_normals;
//	std::vector<Vec3d> m_tangeants;



};

}
