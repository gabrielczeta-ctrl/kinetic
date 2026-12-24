#ifndef OPENMW_COMPONENTS_JOLTHELPERS_AABB_H
#define OPENMW_COMPONENTS_JOLTHELPERS_AABB_H

#include <osg/Matrixd>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

#include <components/misc/convert.hpp>

namespace PhysicsSystemHelpers
{
    inline JPH::AABox getAabb(
        const JPH::Shape* shape, const JPH::RMat44& transform, const JPH::Vec3& scale = JPH::Vec3(1.0f, 1.0f, 1.0f))
    {
        // Jolt's Shape::GetWorldSpaceBounds expects the center-of-mass transform
        // rather than the shape-origin transform. Shapes with non-zero center of
        // mass (e.g. RotatedTranslatedShape / CompoundShape built from NIF
        // RootCollisionNode meshes with local child translation, such as
        // ex_hlaalu_bridge_04.nif) otherwise get shifted by -R * (scale * COM)
        // and assigned to the wrong navmesh tiles.
        const JPH::Vec3 validScale = shape->MakeScaleValid(scale);
        const JPH::Vec3 comOffset = transform.Multiply3x3(validScale * shape->GetCenterOfMass());
        JPH::RMat44 comTransform = transform;
        comTransform.SetTranslation(transform.GetTranslation() + JPH::RVec3(comOffset));
        return shape->GetWorldSpaceBounds(comTransform, validScale);
    }

    inline JPH::AABox getAabb(
        const JPH::Shape& shape, const JPH::RMat44& transform, const JPH::Vec3& scale = JPH::Vec3(1.0f, 1.0f, 1.0f))
    {
        return getAabb(&shape, transform, scale);
    }

    inline JPH::AABox getAabb(const JPH::Shape* shape, const osg::Matrixd& transform)
    {
        osg::Vec3d trans;
        osg::Vec3d scale;
        osg::Quat rot;
        osg::Quat scaleOrient;
        transform.decompose(trans, rot, scale, scaleOrient);
        const JPH::RMat44 joltTransform = JPH::RMat44::sRotationTranslation(
            Misc::Convert::toJolt(rot).Normalized(), Misc::Convert::toJolt<JPH::RVec3>(trans));
        return getAabb(shape, joltTransform, Misc::Convert::toJolt<JPH::Vec3>(scale));
    }

    inline JPH::AABox getAabb(const JPH::Shape& shape, const osg::Matrixd& transform)
    {
        return getAabb(&shape, transform);
    }
}

#endif
