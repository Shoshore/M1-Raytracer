#ifndef MESH_H
#define MESH_H


#include <vector>
#include <string>
#include "Vec3.h"
#include "Ray.h"
#include "Triangle.h"
#include "Material.h"

#include <GL/glut.h>

#include <cfloat>

struct MeshVertex {
    inline MeshVertex () {}
    inline MeshVertex (const Vec3 & _p, const Vec3 & _n) : position (_p), normal (_n) , u(0) , v(0) {}
    inline MeshVertex (const MeshVertex & vertex) : position (vertex.position), normal (vertex.normal) , u(vertex.u) , v(vertex.v) {}
    inline virtual ~MeshVertex () {}
    inline MeshVertex & operator = (const MeshVertex & vertex) {
        position = vertex.position;
        normal = vertex.normal;
        u = vertex.u;
        v = vertex.v;
        return (*this);
    }
    Vec3 position;
    Vec3 normal;
    float u,v;
};

struct MeshTriangle {
    inline MeshTriangle () {
        v[0] = v[1] = v[2] = 0;
    }
    inline MeshTriangle (const MeshTriangle & t) {
        v[0] = t.v[0];   v[1] = t.v[1];   v[2] = t.v[2];
    }
    inline MeshTriangle (unsigned int v0, unsigned int v1, unsigned int v2) {
        v[0] = v0;   v[1] = v1;   v[2] = v2;
    }
    unsigned int & operator [] (unsigned int iv) { return v[iv]; }
    unsigned int operator [] (unsigned int iv) const { return v[iv]; }
    inline virtual ~MeshTriangle () {}
    inline MeshTriangle & operator = (const MeshTriangle & t) {
        v[0] = t.v[0];   v[1] = t.v[1];   v[2] = t.v[2];
        return (*this);
    }
    // membres :
    unsigned int v[3];
};


struct AABB {
    Vec3 minCorner, maxCorner;

    AABB() {
        minCorner = Vec3( FLT_MAX,  FLT_MAX,  FLT_MAX);
        maxCorner = Vec3(-FLT_MAX, -FLT_MAX, -FLT_MAX);
    }

    void expand(const Vec3& p) {
        for(int i=0;i<3;i++) {
            minCorner[i] = std::min(minCorner[i], p[i]);
            maxCorner[i] = std::max(maxCorner[i], p[i]);
        }
    }

    bool intersectRay(const Ray& ray, float& tmin, float& tmax) const {
        tmin = 0;
        tmax = FLT_MAX;

        for(int i=0;i<3;i++) {
            float invD = 1.f / ray.direction()[i];
            float t0 = (minCorner[i] - ray.origin()[i]) * invD;
            float t1 = (maxCorner[i] - ray.origin()[i]) * invD;
            if(invD < 0) std::swap(t0, t1);

            tmin = std::max(tmin, t0);
            tmax = std::min(tmax, t1);

            if(tmax <= tmin) return false;
        }
        return true;
    }
};


struct KDNode {
    AABB box;
    KDNode *left = nullptr;
    KDNode *right = nullptr;
    std::vector<unsigned int> triangleIndices;
};


class Mesh {
protected:
    void build_positions_array() {
        positions_array.resize( 3 * vertices.size() );
        for( unsigned int v = 0 ; v < vertices.size() ; ++v ) {
            positions_array[3*v + 0] = vertices[v].position[0];
            positions_array[3*v + 1] = vertices[v].position[1];
            positions_array[3*v + 2] = vertices[v].position[2];
        }
    }
    void build_normals_array() {
        normalsArray.resize( 3 * vertices.size() );
        for( unsigned int v = 0 ; v < vertices.size() ; ++v ) {
            normalsArray[3*v + 0] = vertices[v].normal[0];
            normalsArray[3*v + 1] = vertices[v].normal[1];
            normalsArray[3*v + 2] = vertices[v].normal[2];
        }
    }
    void build_UVs_array() {
        uvs_array.resize( 2 * vertices.size() );
        for( unsigned int vert = 0 ; vert < vertices.size() ; ++vert ) {
            uvs_array[2*vert + 0] = vertices[vert].u;
            uvs_array[2*vert + 1] = vertices[vert].v;
        }
    }
    void build_triangles_array() {
        triangles_array.resize( 3 * triangles.size() );
        for( unsigned int t = 0 ; t < triangles.size() ; ++t ) {
            triangles_array[3*t + 0] = triangles[t].v[0];
            triangles_array[3*t + 1] = triangles[t].v[1];
            triangles_array[3*t + 2] = triangles[t].v[2];
        }
    }
public:
    std::vector<MeshVertex> vertices;
    std::vector<MeshTriangle> triangles;

    std::vector< float > positions_array;
    std::vector< float > normalsArray;
    std::vector< float > uvs_array;
    std::vector< unsigned int > triangles_array;

    Material material;
    KDNode* kdRoot;
    Mesh() : kdRoot(nullptr) {}

    void loadOFF (const std::string & filename);
    void recomputeNormals ();
    void centerAndScaleToUnit ();
    void scaleUnit ();


    virtual
    void build_arrays() {
        recomputeNormals();
        build_positions_array();
        build_normals_array();
        build_UVs_array();
        build_triangles_array();
    }


    void translate( Vec3 const & translation ){
        for( unsigned int v = 0 ; v < vertices.size() ; ++v ) {
            vertices[v].position += translation;
        }
    }

    void apply_transformation_matrix( Mat3 transform )
    {
        for( unsigned int v = 0 ; v < vertices.size() ; ++v )
        {
            vertices[v].position = transform*vertices[v].position;
        }

        recomputeNormals();
        build_positions_array();
        build_normals_array();
    }

    void scale( Vec3 const & scale ){
        Mat3 scale_matrix(scale[0], 0., 0.,
                0., scale[1], 0.,
                0., 0., scale[2]); //Matrice de transformation de mise à l'échelle
        apply_transformation_matrix( scale_matrix );
    }

    void rotate_x ( float angle ){
        float x_angle = angle * M_PI / 180.;
        Mat3 x_rotation(1., 0., 0.,
                        0., cos(x_angle), -sin(x_angle),
                        0., sin(x_angle), cos(x_angle));
        apply_transformation_matrix( x_rotation );
    }

    void rotate_y ( float angle ){
        float y_angle = angle * M_PI / 180.;
        Mat3 y_rotation(cos(y_angle), 0., sin(y_angle),
                        0., 1., 0.,
                        -sin(y_angle), 0., cos(y_angle));
        apply_transformation_matrix( y_rotation );
    }

    void rotate_z ( float angle ){
        float z_angle = angle * M_PI / 180.;
        Mat3 z_rotation(cos(z_angle), -sin(z_angle), 0.,
                        sin(z_angle), cos(z_angle), 0.,
                        0., 0., 1.);
        apply_transformation_matrix( z_rotation );
    }


    void draw() const {
        if( triangles_array.size() == 0 ) return;
        GLfloat material_color[4] = {material.diffuse_material[0],
                                     material.diffuse_material[1],
                                     material.diffuse_material[2],
                                     1.0};

        GLfloat material_specular[4] = {material.specular_material[0],
                                        material.specular_material[1],
                                        material.specular_material[2],
                                        1.0};

        GLfloat material_ambient[4] = {material.ambient_material[0],
                                       material.ambient_material[1],
                                       material.ambient_material[2],
                                       1.0};

        glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, material_specular);
        glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, material_color);
        glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, material_ambient);
        glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, material.shininess);

        glEnableClientState(GL_VERTEX_ARRAY) ;
        glEnableClientState (GL_NORMAL_ARRAY);
        glNormalPointer (GL_FLOAT, 3*sizeof (float), (GLvoid*)(normalsArray.data()));
        glVertexPointer (3, GL_FLOAT, 3*sizeof (float) , (GLvoid*)(positions_array.data()));
        glDrawElements(GL_TRIANGLES, triangles_array.size(), GL_UNSIGNED_INT, (GLvoid*)(triangles_array.data()));

    }


    RayTriangleIntersection intersect_Slow( Ray const & ray ) const
    {
        RayTriangleIntersection closestIntersection;
        closestIntersection.t = FLT_MAX;
        closestIntersection.intersectionExists = false;

        const float EPS = 1e-8f;
        size_t triangle_count = triangles.size();

        const Vec3 &ro = ray.origin();
        const Vec3 &rd = ray.direction();

        for (size_t i = 0; i < triangle_count; ++i)
        {
            const MeshTriangle &tri = triangles[i];

            const Vec3 &A = vertices[tri.v[0]].position;
            const Vec3 &B = vertices[tri.v[1]].position;
            const Vec3 &C = vertices[tri.v[2]].position;

            // Möller–Trumbore:
            Vec3 edge1 = B - A;
            Vec3 edge2 = C - A;
            Vec3 pvec = Vec3::cross(rd, edge2);
            float det = Vec3::dot(edge1, pvec);

            if (fabs(det) < EPS)
            {
                continue;
            } 

            float invDet = 1.0f / det;
            Vec3 tvec = ro - A;
            float u = Vec3::dot(tvec, pvec) * invDet;
            if (u < 0.0f || u > 1.0f)
            {
                continue;
            }

            Vec3 qvec = Vec3::cross(tvec, edge1);
            float v = Vec3::dot(rd, qvec) * invDet;
            if (v < 0.0f || u + v > 1.0f)
            {
                continue;
            }

            float t = Vec3::dot(edge2, qvec) * invDet;
            if (t <= 1e-6f)
            {
                continue;
            }

            if (t < closestIntersection.t)
            {
                closestIntersection.intersectionExists = true;
                closestIntersection.t = t;
                closestIntersection.tIndex = (unsigned int)i;

                closestIntersection.w1 = u;
                closestIntersection.w2 = v;
                closestIntersection.w0 = 1.0f - u - v;

                closestIntersection.intersection = ro + rd * t;

                const Vec3 &n0 = vertices[tri.v[0]].normal;
                const Vec3 &n1 = vertices[tri.v[1]].normal;
                const Vec3 &n2 = vertices[tri.v[2]].normal;

                closestIntersection.normal = n0 * closestIntersection.w0 + n1 * closestIntersection.w1 + n2 * closestIntersection.w2;
                closestIntersection.normal.normalize();
            }
        }

        return closestIntersection;
    }

    RayTriangleIntersection intersect(const Ray &ray) const
    {
        if (!kdRoot) {
            return intersect_Slow(ray);
        }

        return intersectNode(kdRoot, ray);
    }

    void buildKDTree() {
        std::vector<unsigned int> all(triangles.size());
        for(unsigned int i=0;i<triangles.size();i++) all[i]=i;
        kdRoot = buildNode(all, 0);
    }

    KDNode* buildNode(const std::vector<unsigned int>& triList, int depth) {
        if(triList.empty()) return nullptr;

        KDNode* node = new KDNode();

        // Build node AABB
        for(unsigned int t : triList) {
            const MeshTriangle& tri = triangles[t];
            node->box.expand(vertices[tri.v[0]].position);
            node->box.expand(vertices[tri.v[1]].position);
            node->box.expand(vertices[tri.v[2]].position);
        }

        if(triList.size() <= 4 || depth >= 20) {
            node->triangleIndices = triList;
            return node;
        }

        int axis = depth % 3;
        float mid = (node->box.minCorner[axis] + node->box.maxCorner[axis]) * 0.5f;

        std::vector<unsigned int> left, right;
        left.reserve(triList.size());
        right.reserve(triList.size());

        for(unsigned int t : triList) {
            const MeshTriangle& tri = triangles[t];
            float c =
                (vertices[tri.v[0]].position[axis] +
                 vertices[tri.v[1]].position[axis] +
                 vertices[tri.v[2]].position[axis]) / 3.f;

            (c < mid ? left : right).push_back(t);
        }

        if(left.empty() || right.empty()) {
            node->triangleIndices = triList;
            return node;
        }

        node->left  = buildNode(left,  depth+1);
        node->right = buildNode(right, depth+1);
        return node;
    }

    RayTriangleIntersection intersectNode(const KDNode* node, const Ray& ray) const {
        RayTriangleIntersection best;
        best.intersectionExists = false;
        best.t = FLT_MAX;

        float tmin, tmax;
        if(!node->box.intersectRay(ray, tmin, tmax))
            return best;

        // Leaf
        if(!node->left && !node->right) {
            for(unsigned int t : node->triangleIndices) {

                const MeshTriangle& tri = triangles[t];
                const Vec3& A = vertices[tri.v[0]].position;
                const Vec3& B = vertices[tri.v[1]].position;
                const Vec3& C = vertices[tri.v[2]].position;

                Vec3 e1 = B - A;
                Vec3 e2 = C - A;

                Vec3 p = Vec3::cross(ray.direction(), e2);
                float det = Vec3::dot(e1, p);

                if (fabs(det) < 1e-8f) continue;

                float invDet = 1.f / det;

                Vec3 tvec = ray.origin() - A;
                float u = Vec3::dot(tvec, p) * invDet;
                if(u < 0 || u > 1) continue;

                Vec3 q = Vec3::cross(tvec, e1);
                float v = Vec3::dot(ray.direction(), q) * invDet;
                if(v < 0 || u+v > 1) continue;

                float tHit = Vec3::dot(e2, q) * invDet;
                if(tHit <= 1e-6f) continue;

                if(tHit < best.t) {
                    best.intersectionExists = true;
                    best.t = tHit;
                    best.tIndex = t;

                    best.w1 = u;
                    best.w2 = v;
                    best.w0 = 1.f - u - v;

                    best.intersection = ray.origin() + ray.direction()*tHit;

                    const Vec3& n0 = vertices[tri.v[0]].normal;
                    const Vec3& n1 = vertices[tri.v[1]].normal;
                    const Vec3& n2 = vertices[tri.v[2]].normal;
                    best.normal = n0*best.w0 + n1*best.w1 + n2*best.w2;
                    best.normal.normalize();
                }
            }
            return best;
        }

        // Internal node
        RayTriangleIntersection L = intersectNode(node->left,  ray);
        RayTriangleIntersection R = intersectNode(node->right, ray);

        if (L.intersectionExists && R.intersectionExists)
        {
            return (L.t < R.t ? L : R);
        }
        if (L.intersectionExists)
        {
            return L;
        }
        return R;
    }
};

#endif
