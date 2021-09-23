#pragma once

#include <BaseMesh.h>
#include <loader/MeshObj.h>
#include <GL/glew.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <GL/glut.h>
#include <GL/freeglut_std.h>
#include <GL/freeglut_ext.h>

namespace robot {

std::shared_ptr<BaseMesh> BaseMesh::load(const std::filesystem::path & path)  {
    if (path.extension() == ".obj") {
        std::shared_ptr<BaseMesh> mesh = std::shared_ptr<BaseMesh>(new MeshObj());
        if (mesh->loadFilename(path.u8string())) return mesh;
        else std::cerr << "Cannot read file " << path << " with extention OBJ " << std::endl;
    }

    std::cerr << "No loader for file " << path << " with extention " << path.extension() << std::endl;

    return NULL;
}

void BaseMesh::draw() {


  std::vector<TVec3> & X = m_points;
  std::vector<TTriangle> & triangles = m_triangles;
//  std::vector<TTexCoord> & textures = m_textures;

  glEnable(GL_LIGHTING);
  glEnable(GL_CULL_FACE);
  glColor3f(1.0 , 1.0, 1.0);

  glVertexPointer(3,GL_DOUBLE, 0, &X[0]);

//  if (!flag.isActive(DisplayFlag::WIREFRAME)) {
  glDrawElements(GL_TRIANGLES, triangles.size() * 3, GL_UNSIGNED_INT, &triangles[0]);
//  } else {
//      glDrawElements(GL_LINES, lines.size() * TLine::size(), GL_UNSIGNED_INT, &lines[0]);
//  }

  glDisable(GL_LIGHTING);
  glDisable(GL_CULL_FACE);
}

}
