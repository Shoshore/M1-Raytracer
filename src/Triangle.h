#ifndef TRIANGLE_H
#define TRIANGLE_H
#include "Vec3.h"
#include "Ray.h"
#include "Plane.h"

struct RayTriangleIntersection{
    bool intersectionExists;
    float t;
    float w0,w1,w2;
    unsigned int tIndex;
    Vec3 intersection;
    Vec3 normal;
};

class Triangle {
private:
    Vec3 m_c[3] , m_normal;
    float area;
public:
    Triangle() {}
    Triangle( Vec3 const & c0 , Vec3 const & c1 , Vec3 const & c2 ) {
        m_c[0] = c0;
        m_c[1] = c1;
        m_c[2] = c2;
        updateAreaAndNormal();
    }
    void updateAreaAndNormal() {
        Vec3 nNotNormalized = Vec3::cross( m_c[1] - m_c[0] , m_c[2] - m_c[0] );
        float norm = nNotNormalized.length();
        m_normal = nNotNormalized / norm;
        area = norm / 2.f;
    }
    void setC0( Vec3 const & c0 ) { m_c[0] = c0; } // remember to update the area and normal afterwards!
    void setC1( Vec3 const & c1 ) { m_c[1] = c1; } // remember to update the area and normal afterwards!
    void setC2( Vec3 const & c2 ) { m_c[2] = c2; } // remember to update the area and normal afterwards!
    Vec3 const & normal() const { return m_normal; }
    Vec3 projectOnSupportPlane( Vec3 const & p ) const
    {
        //TODO completer
        return (p - Vec3::dot(p - m_c[0], m_normal) * m_normal);
    }
    float squareDistanceToSupportPlane( Vec3 const & p ) const
    {
        //TODO completer
        float result = Vec3::dot(p - m_c[0], m_normal);
        return (result * result);
    }

    float distanceToSupportPlane( Vec3 const & p ) const
    { 
        return sqrt( squareDistanceToSupportPlane(p) );
    }

    bool isParallelTo( Line const & L ) const
    {
        //TODO completer
        return fabs(Vec3::dot(m_normal, L.direction())) < 1e-6f;
    }

    Vec3 getIntersectionPointWithSupportPlane( Line const & L ) const
    {
        // you should check first that the line is not parallel to the plane!
        //TODO completer
        float denom = Vec3::dot(m_normal, L.direction());
        if (fabs(denom) < 1e-6f)
        {
            return L.origin();
        }
        float t = Vec3::dot(m_c[0] - L.origin(), m_normal) / denom;
        return L.origin() + t * L.direction();
    }

    void computeBarycentricCoordinates( Vec3 const & p , float & u0 , float & u1 , float & u2 ) const
    {
        //TODO Complete
        Vec3 v0 = m_c[1] - m_c[0];
        Vec3 v1 = m_c[2] - m_c[0];
        Vec3 v2 = p - m_c[0];

        float d00 = Vec3::dot(v0, v0);
        float d01 = Vec3::dot(v0, v1);
        float d11 = Vec3::dot(v1, v1);
        float d20 = Vec3::dot(v2, v0);
        float d21 = Vec3::dot(v2, v1);

        float denom = d00 * d11 - d01 * d01;
        float inverseDenom = 1.f / denom;
        u1 = (d11 * d20 - d01 * d21) * inverseDenom;
        u2 = (d00 * d21 - d01 * d20) * inverseDenom;
        u0 = 1.f - u1 - u2;
    }

    RayTriangleIntersection getIntersection( Ray const & ray ) const {
        RayTriangleIntersection result;
        result.intersectionExists = false;
        // 1) check that the ray is not parallel to the triangle:
        float denom = Vec3::dot(m_normal, ray.direction());
        if (fabs(denom) < 1e-6f)
        {
            return result;
        }
        // 2) check that the triangle is "in front of" the ray:
        float t = Vec3::dot(m_c[0] - ray.origin(), m_normal) / denom;
        if (t < 0.f)
        {
            return result;
        }
        // 3) check that the intersection point is inside the triangle:
        // CONVENTION: compute u,v such that p = w0*c0 + w1*c1 + w2*c2, check that 0 <= w0,w1,w2 <= 1
        Vec3 P = ray.origin() + t * ray.direction();

        // 4) Finally, if all conditions were met, then there is an intersection! :
        float w0, w1, w2;

        computeBarycentricCoordinates(P, w0, w1, w2);
        if (w0 < 0 || w1 < 0 || w2 < 0)
        {
            return result;
        }

        result.intersectionExists = true;

        result.t = t;

        result.w0 = w0;
        result.w1 = w1;
        result.w2 = w2;

        result.intersection = P;

        result.normal = m_normal;

        return result;
    }
};
#endif
