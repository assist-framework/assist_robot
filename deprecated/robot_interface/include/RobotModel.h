#pragma once

namespace robot {

	struct ModelMesh {
	  ModelMesh(unsigned npos,const double * pos,unsigned ntri,const unsigned * tri)
	  : m_npos(npos)
	  , m_pos(pos)
	  , m_ntri(ntri)
	  , m_tri(tri) {}


	  inline unsigned getNpositions() const { return m_npos; }

	  inline double getPosition(unsigned p) const { return m_pos[p]; }

	  inline unsigned getNtriangles() const { return m_ntri; }

	  inline unsigned getTriangle(unsigned t) const { return m_tri[t]; }

	  unsigned m_npos;
	  const double * m_pos;
	  unsigned m_ntri;
	  const unsigned * m_tri;
	};

class Model {
public:

  //Temporary function to change the behavior if the denhavit is modified
  virtual bool isModified() const = 0;

  virtual double getTheta(int i) const = 0;

  virtual double getAlpha(int i) const = 0;

  virtual double getOffset(int i) const = 0;

  virtual double getLength(int i) const = 0;

  virtual double getMinValues(int i) const = 0;

  virtual double getMaxValues(int i) const = 0;

  virtual unsigned getSize() const = 0;

  virtual const ModelMesh getMesh(int i) const = 0;
};

}
