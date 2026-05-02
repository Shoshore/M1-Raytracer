#ifndef SCENE_H
#define SCENE_H

#include <vector>
#include <string>
#include "Mesh.h"
#include "Sphere.h"
#include "Square.h"


#include <GL/glut.h>


enum LightType {
    LightType_Spherical,
    LightType_Quad
};


struct Light {
    Vec3 material;
    bool isInCamSpace;
    LightType type;

    Vec3 pos;
    float radius;

    Mesh quad;

    float powerCorrection;

    Light() : powerCorrection(1.0) {}

};

struct RaySceneIntersection{
    bool intersectionExists;
    unsigned int typeOfIntersectedObject;
    unsigned int objectIndex;
    float t;
    RayTriangleIntersection rayMeshIntersection;
    RaySphereIntersection raySphereIntersection;
    RaySquareIntersection raySquareIntersection;
    RaySceneIntersection() : intersectionExists(false) , t(FLT_MAX) {}
};



class Scene {
    std::vector< Mesh > meshes;
    std::vector< Sphere > spheres;
    std::vector< Square > squares;
    std::vector< Light > lights;

public:


    Scene() {
    }

    void draw() {
        // iterer sur l'ensemble des objets, et faire leur rendu :
        for( unsigned int It = 0 ; It < meshes.size() ; ++It ) {
            Mesh const & mesh = meshes[It];
            mesh.draw();
        }
        for( unsigned int It = 0 ; It < spheres.size() ; ++It ) {
            Sphere const & sphere = spheres[It];
            sphere.draw();
        }
        for( unsigned int It = 0 ; It < squares.size() ; ++It ) {
            Square const & square = squares[It];
            square.draw();
        }
    }




    RaySceneIntersection computeIntersection(Ray const & ray)
    {
        RaySceneIntersection result;
        //TODO calculer les intersections avec les objets de la scene et garder la plus proche
        // Sphere
        size_t sphere_size = spheres.size();
        for( unsigned int It = 0 ; It < sphere_size; It++)
        {
            const Sphere &sphere = spheres[It];
            const RaySphereIntersection intersection = sphere.intersect(ray);
            if (intersection.intersectionExists && intersection.t > 1e-3f)
            {
                if (intersection.t < result.t)
                {
                    result.intersectionExists = true;
                    result.objectIndex = It;
                    result.typeOfIntersectedObject = 1;
                    result.t = intersection.t;
                    result.raySphereIntersection = intersection;
                }
            }
        }
        // square
        size_t square_size = squares.size();
        for( unsigned int It = 0 ; It <square_size; It ++)
        {
            const Square & square = squares[It];
            const RaySquareIntersection intersection = square.intersect(ray);
            if (intersection.intersectionExists && intersection.t > 1e-3f)
            {
                if (intersection.t < result.t)
                {
                    result.intersectionExists = true;
                    result.objectIndex = It;
                    result.typeOfIntersectedObject = 2;
                    result.t = intersection.t;
                    result.raySquareIntersection = intersection;
                }
            }
        }

        // Mesh
        size_t mesh_size = meshes.size();
        for (unsigned int It = 0; It < mesh_size; It++)
        {
            const Mesh & mesh = meshes[It];
            const RayTriangleIntersection intersection = mesh.intersect(ray);
            if (intersection.intersectionExists && intersection.t > 1e-3f)
            {
                if (intersection.t < result.t)
                {
                    result.intersectionExists = true;
                    result.objectIndex = It;
                    result.typeOfIntersectedObject = 0;
                    result.t = intersection.t;
                    result.rayMeshIntersection = intersection;
                }
            }
        }
        return result;
    }

    void getIntersectionData(
        const RaySceneIntersection& inter,
        const Ray& ray,
        Vec3& point,
        Vec3& normal,
        const Material*& materialPtr
    )
    {
        switch (inter.typeOfIntersectedObject) {
            case 1: {
                const Sphere& s = spheres[inter.objectIndex];
                point = ray.origin() + ray.direction() * inter.raySphereIntersection.t;
                normal = inter.raySphereIntersection.normal;
                materialPtr = &s.material;
            } break;

            case 2: {
                const Square& sq = squares[inter.objectIndex];
                point = ray.origin() + ray.direction() * inter.raySquareIntersection.t;
                normal = inter.raySquareIntersection.normal;
                materialPtr = &sq.material;
            } break;

            default: {
                const Mesh& m = meshes[inter.objectIndex];
                point = inter.rayMeshIntersection.intersection;
                normal = inter.rayMeshIntersection.normal;
                materialPtr = &m.material;
            } break;
        }
    }


    Vec3 computeLighting(
    const Vec3& point,
    const Vec3& normal,
    const Vec3& viewDir,
    const Material* materialPtr
    )
    {
        Vec3 color(0.f, 0.f, 0.f);

        for (const Light& light : lights)
        {
            const int Nsamples = 40;
            int Nvisible = 0;
            float areaSize = light.radius;

            Vec3 lightToPoint = light.pos - point;
            float distanceToLight = lightToPoint.length();
            Vec3 lightDir = lightToPoint / distanceToLight;
            Vec3 lightRight(1, 0, 0);

            if (fabs(Vec3::dot(lightRight, normal)) > 0.9f)
            {
                lightRight = Vec3(0, 1, 0);
            }
            Vec3 lightUp = Vec3::cross(lightRight, lightToPoint);
            lightUp.normalize();
            lightRight = Vec3::cross(lightUp, lightToPoint);
            lightRight.normalize();

            // Échantillonnage
            for (int i = 0; i < Nsamples; i++)
            {
                float rx = ((float)rand() / RAND_MAX - 0.5f) * areaSize;
                float ry = ((float)rand() / RAND_MAX - 0.5f) * areaSize;
                Vec3 samplePos = light.pos + lightRight * rx + lightUp * ry;

                Vec3 shadowVec = samplePos - point;
                float distToSample = shadowVec.length();
                Ray shadowRay(point + normal * 1e-3f, shadowVec / distToSample);
                RaySceneIntersection shadowIsect = computeIntersection(shadowRay);
                if (!(shadowIsect.intersectionExists && shadowIsect.t < distToSample))
                {
                    Nvisible++;
                }
            }

            float shadowFactor = (float)Nvisible / (float)Nsamples;
            // phong
            // Diffuse
            float diff = std::max(Vec3::dot(normal, lightDir), 0.f);
            Vec3 diffuse = materialPtr->diffuse_material * diff;
            // Specular
            Vec3 reflectDir = 2.f * Vec3::dot(normal, lightDir) * normal - lightDir;
            reflectDir.normalize();
            // Accumulation
            float spec = powf(std::max(Vec3::dot(viewDir, reflectDir), 0.f), materialPtr->shininess);
            Vec3 specular = materialPtr->specular_material * spec;

            color += (diffuse + specular) * light.material * light.powerCorrection * shadowFactor;
        }

        return color;
    }


    Vec3 computeReflection(
        const Vec3& point,
        const Vec3& normal,
        const Material* materialPtr,
        int bounce,
        const Ray& ray
    )
    {
        Vec3 reflectDir = ray.direction() - 2.f * Vec3::dot(ray.direction(), normal) * normal;
        reflectDir.normalize();
        Ray reflectRay(point + normal * 1e-3f, reflectDir);

        return rayTraceRecursive(reflectRay, bounce - 1) * materialPtr->specular_material;
    }


    Vec3 computeReflectionRefraction(
    const Vec3& point,
    const Vec3& normal,
    const Vec3& rayDir,
    const Material* materialPtr,
    int NRemainingBounces
    )
    {
        float n1 = 1.f;
        float n2 = materialPtr->index_medium;

        Vec3 dir = rayDir;
        dir.normalize();

        // entré / sorti
        bool entering = Vec3::dot(dir, normal) < 0.f;
        Vec3 n = normal;
        if (!entering)
        {
                std::swap(n1, n2);
                n = -1.f * normal;
        }
        
        float nRatio = n1 / n2;
        float cosI = std::abs(Vec3::dot(n, dir));
        float sinT2 = nRatio * nRatio * (1.f - cosI * cosI);
        const float eps = 1e-3f;

        auto schlick = [&](float cosTheta, float etaI, float etaT) {
            float r0 = (etaI - etaT) / (etaI + etaT);
            r0 = r0 * r0;
            float x = 1.f - cosTheta;
            return r0 + (1.f - r0) * x * x * x * x * x;
        };

        Vec3 color(0.f, 0.f, 0.f);

        // Réflexion totale
        if (sinT2 > 1.f) {
            Vec3 reflectDir = dir - 2.f * Vec3::dot(dir, n) * n;
            reflectDir.normalize();
            // Offset -> x auto inter
            Ray reflectRay(point + n * eps, reflectDir);
            color += rayTraceRecursive(reflectRay, NRemainingBounces - 1);
            return color;
        }

        // Réfraction possible
        float cosT = sqrtf(1.f - sinT2);
        Vec3 refractDir = nRatio * dir + (nRatio * cosI - cosT) * n;
        refractDir.normalize();

        Vec3 reflectDir = dir - 2.f * Vec3::dot(dir, n) * n;
        reflectDir.normalize();

        // Fresnel
        float F = schlick(cosI, n1, n2);
        float T = 1.f - F;
        float transparency = materialPtr->transparency;

        float weightRefl = F;
        float weightRefr = T * transparency;

        float sum = weightRefl + weightRefr;
        if (sum > 1e-6f) {
            weightRefl /= sum;
            weightRefr /= sum;
        }

        Ray reflectRay(point + n * eps, reflectDir);
        color += rayTraceRecursive(reflectRay, NRemainingBounces - 1) * weightRefl;

        Ray refractRay(point - n * eps, refractDir);
        color += rayTraceRecursive(refractRay, NRemainingBounces - 1) * weightRefr;

        return color;
    }


    Vec3 rayTraceRecursive( Ray ray , int NRemainingBounces )
    {
        //TODO RaySceneIntersection raySceneIntersection = computeIntersection(ray);

        Vec3 color = {0., 0., 0.};
        RaySceneIntersection intersection = computeIntersection(ray);
        
        if (!intersection.intersectionExists)
        {
            return Vec3(0.1, 0.1, 0.1);
        }
        
        Vec3 point, normal;
        const Material *materialPtr = nullptr;

        getIntersectionData(intersection, ray, point, normal, materialPtr);

        if (materialPtr->type != Material_Glass && Vec3::dot(normal, ray.direction()) > 0.f)
        {
            normal = -1.f * normal;
        }

        Vec3 viewDir = -1 * ray.direction();
        viewDir.normalize();
        if (materialPtr->type != Material_Glass)
        {
            color = computeLighting(point, normal, viewDir, materialPtr);
        }

        if (NRemainingBounces <= 0)
        {
            return color;
        }

        // Réflexion
        if (materialPtr->type == Material_Mirror)
        {
            color += computeReflection(point, normal, materialPtr, NRemainingBounces, ray);
        } 
        // Transparence
        if (materialPtr->type == Material_Glass)
        {
            color += computeReflectionRefraction(point, normal, ray.direction(), materialPtr, NRemainingBounces);
        }
        return color;
    }

    Vec3 rayTrace( Ray const & rayStart ) {
        //TODO appeler la fonction recursive
        int maxBounces = 20;
        return rayTraceRecursive(rayStart, maxBounces);
    }

    void setup_single_sphere() {
        meshes.clear();
        spheres.clear();
        squares.clear();
        lights.clear();

        {
            lights.resize( lights.size() + 1 );
            Light & light = lights[lights.size() - 1];
            light.pos = Vec3(-5,5,5);
            light.radius = 2.5f;
            light.powerCorrection = 2.f;
            light.type = LightType_Spherical;
            light.material = Vec3(1,1,1);
            light.isInCamSpace = false;
        }
        {
            spheres.resize( spheres.size() + 1 );
            Sphere & s = spheres[spheres.size() - 1];
            s.m_center = Vec3(1. , 0. , 0.);
            s.m_radius = 1.f;
            s.build_arrays();
            s.material.type = Material_Mirror;
            s.material.diffuse_material = Vec3( 1.,0.,0 );
            s.material.specular_material = Vec3( 0.2,0.2,0.2 );
            s.material.shininess = 20;
        }
        {
            spheres.resize( spheres.size() + 1 );
            Sphere & s = spheres[spheres.size() - 1];
            s.m_center = Vec3(-1. , 0. , 0.);
            s.m_radius = 1.f;
            s.build_arrays();
            s.material.type = Material_Mirror;
            s.material.diffuse_material = Vec3( 0.,1.,0 );
            s.material.specular_material = Vec3( 0.2,0.2,0.2 );
            s.material.shininess = 20;
        }
    }

    void setup_single_square() {
        meshes.clear();
        spheres.clear();
        squares.clear();
        lights.clear();

        {
            lights.resize( lights.size() + 1 );
            Light & light = lights[lights.size() - 1];
            light.pos = Vec3(-5,5,5);
            light.radius = 2.5f;
            light.powerCorrection = 2.f;
            light.type = LightType_Spherical;
            light.material = Vec3(1,1,1);
            light.isInCamSpace = false;
        }

        {
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.,0.,0. );
            s.material.specular_material = Vec3( 0.8,0.8,0.8 );
            s.material.shininess = 20;
        }
        {
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 1.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.,0.,0. );
            s.material.specular_material = Vec3( 0.8,0.8,0.8 );
            s.material.shininess = 20;
        }
    }

    void setup_cornell_box(){
        meshes.clear();
        spheres.clear();
        squares.clear();
        lights.clear();

        {
            lights.resize( lights.size() + 1 );
            Light & light = lights[lights.size() - 1];
            light.pos = Vec3( 0.0, 1.5, 0.0 );
            light.radius = 2.5f;
            light.powerCorrection = 2.f;
            light.type = LightType_Spherical;
            light.material = Vec3(1,1,1);
            light.isInCamSpace = false;
        }

        { //Back Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.scale(Vec3(2., 2., 1.));
            s.translate(Vec3(0., 0., -2.));
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3(1.0, 0.5, 0.8);
            s.material.specular_material = Vec3( 1.,1.,1. );
            s.material.shininess = 16;
        }

        { //Left Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.scale(Vec3(2., 2., 1.));
            s.translate(Vec3(0., 0., -2.));
            s.rotate_y(90);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.,0.,0. );
            s.material.specular_material = Vec3( 1.,0.,0. );
            s.material.shininess = 16;
        }

        { //Right Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_y(-90);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3( 0.7,0.7,0.7 );
            s.material.specular_material = Vec3( 0.0,1.0,0.0 );
            s.material.shininess = 16;
        }

        { //Floor
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_x(-90);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.0,1.0,0.0 );
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }

        { //Ceiling
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_x(90);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3(1.0, 0.6, 0.5);
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }

        { //Front Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_y(180);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.0,1.0,1.0 );
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }


        { //GLASS Sphere
            spheres.resize( spheres.size() + 1 );
            Sphere & s = spheres[spheres.size() - 1];
            s.m_center = Vec3(1.0, -1.25, 0.5);
            s.m_radius = 0.75f;
            s.build_arrays();
            s.material.type = Material_Glass;
            s.material.diffuse_material = Vec3(1., 1., 1.);
            s.material.specular_material = Vec3(1., 1., 1.);
            s.material.shininess = 128;
            s.material.transparency = 1.f;
            s.material.index_medium = 1.3f;
        }


        { //MIRRORED Sphere
            spheres.resize( spheres.size() + 1 );
            Sphere & s = spheres[spheres.size() - 1];
            s.m_center = Vec3(-1.0, -1.25, -0.5);
            s.m_radius = 0.75f;
            s.build_arrays();
            s.material.type = Material_Mirror;
            s.material.diffuse_material = Vec3( 0.,0.,1. );
            s.material.specular_material = Vec3(  1.,1.,1. );
            s.material.shininess = 16;
            s.material.transparency = 0.;
            s.material.index_medium = 0.;
        }
    }

    void setup_mesh(){
        meshes.clear();
        spheres.clear();
        squares.clear();
        lights.clear();

        {
            lights.resize( lights.size() + 1 );
            Light & light = lights[lights.size() - 1];
            light.pos = Vec3( 0.0, 1.5, 0.0 );
            light.radius = 2.5f;
            light.powerCorrection = 2.f;
            light.type = LightType_Spherical;
            light.material = Vec3(1,1,1);
            light.isInCamSpace = false;
        }

        { //Back Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.scale(Vec3(2., 2., 1.));
            s.translate(Vec3(0., 0., -2.));
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3(1.0, 0.5, 0.8);
            s.material.specular_material = Vec3( 1.,1.,1. );
            s.material.shininess = 16;
        }

        { //Left Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.scale(Vec3(2., 2., 1.));
            s.translate(Vec3(0., 0., -2.));
            s.rotate_y(90);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.,0.,0. );
            s.material.specular_material = Vec3( 1.,0.,0. );
            s.material.shininess = 16;
        }

        { //Right Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_y(-90);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3( 0.7,0.7,0.7 );
            s.material.specular_material = Vec3( 0.0,1.0,0.0 );
            s.material.shininess = 16;
        }

        { //Floor
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_x(-90);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.0,1.0,0.0 );
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }

        { //Ceiling
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_x(90);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3(1.0, 0.6, 0.5);
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }

        { //Front Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_y(180);
            s.update_value();
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.0,1.0,1.0 );
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }
        // mirroir
        {
            meshes.resize( meshes.size() + 1 );
            Mesh & mesh = meshes.back();
           
            mesh.loadOFF("mesh/sphere_med.off");
            mesh.scale(Vec3(1.0f, 1.0f, 1.0f));
            mesh.translate(Vec3(-1.0, -0.75, -0.5));
            mesh.rotate_y(180.0f);

            mesh.material.type = Material_Mirror;
            mesh.material.diffuse_material = Vec3(0., 0., 1.);
            mesh.material.specular_material = Vec3(  1.,1.,1. );
            mesh.material.shininess = 16;
            mesh.material.transparency = 0.;
            mesh.material.index_medium = 0.;
            mesh.build_arrays();
            mesh.buildKDTree();
        }
        // transparent
        {
            meshes.resize( meshes.size() + 1 );
            Mesh & mesh = meshes.back();
            mesh.loadOFF("mesh/sphere.off");

            mesh.scale(Vec3(0.7f, 0.7f, 0.7f));
            mesh.translate(Vec3(-1.f, -0.9f, 0.3f));

            mesh.material.type = Material_Glass;
            mesh.material.diffuse_material = Vec3(1., 1., 1.);
            mesh.material.specular_material = Vec3(1., 1., 1.);
            mesh.material.shininess = 128;
            mesh.material.transparency = 1.f;
            mesh.material.index_medium = 1.3f;

            mesh.build_arrays();
            mesh.buildKDTree();
        }

    }
    
};



#endif
