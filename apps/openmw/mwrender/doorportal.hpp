#ifndef OPENMW_MWRENDER_DOORPORTAL_H
#define OPENMW_MWRENDER_DOORPORTAL_H

#include <osg/Matrix>
#include <osg/Vec3f>
#include <osg/ref_ptr>

#include "../mwworld/ptr.hpp"

namespace osg
{
    class Group;
}

namespace Resource
{
    class ResourceSystem;
}

namespace MWWorld
{
    class CellStore;
}

namespace MWRender
{
    /// Prototype of a "seamless door": renders the interior cell behind an exterior load door through the door's
    /// opening, so the room is visible from the street without loading it as an active cell.
    ///
    /// Technique (stencil portal in the main camera, no extra render passes):
    ///  1. after the opaque exterior is drawn, the door mesh is drawn again with colour and depth writes off,
    ///     marking its visible pixels in the stencil buffer;
    ///  2. the door mesh is drawn once more with depth forced to the far plane, only where the stencil is set,
    ///     which "opens" a hole in the depth buffer;
    ///  3. the interior's statics and items, moved so that the interior's exit door coincides with the exterior
    ///     door (facing the other way), are drawn only where the stencil is set.
    /// The proxy has no physics, scripts or AI. It only exists in the main camera (Mask_DoorPortal).
    class DoorPortal
    {
    public:
        DoorPortal(osg::Group* parent, Resource::ResourceSystem* resourceSystem);
        ~DoorPortal();

        /// Show @a interior through @a door. Rebuilds only when the door or the interior changes.
        void set(const MWWorld::Ptr& door, MWWorld::CellStore* interior);

        void clear();

        /// Forget the door without touching its node, e.g. because its cell is being unloaded.
        void onCellUnloaded(const MWWorld::CellStore* cell);

        bool isActive() const { return mRoot != nullptr; }
        const MWWorld::Ptr& getDoor() const { return mDoor; }
        const MWWorld::CellStore* getInterior() const { return mInterior; }

        /// Maps interior coordinates into the exterior (the transform applied to the proxy).
        const osg::Matrix& getInteriorToExterior() const { return mInteriorToExterior; }

        /// The doorway in exterior coordinates: a point in the middle of the door at floor level, the horizontal
        /// direction from the street into the room, and half the width of the opening.
        const osg::Vec3f& getDoorwayCenter() const { return mDoorwayCenter; }
        const osg::Vec3f& getInwardNormal() const { return mInwardNormal; }
        float getDoorwayHalfWidth() const { return mDoorwayHalfWidth; }
        /// How far the door's street side and inner side are from the doorway centre along the inward normal
        /// (negative and positive). Round organic doors are thick.
        float getDoorwayOuterFace() const { return mDoorwayOuterFace; }
        float getDoorwayInnerFace() const { return mDoorwayInnerFace; }

    private:
        bool build(const MWWorld::Ptr& door, MWWorld::CellStore& interior);

        osg::ref_ptr<osg::Group> mParent;
        Resource::ResourceSystem* mResourceSystem;
        osg::ref_ptr<osg::Group> mRoot;
        MWWorld::Ptr mDoor;
        const MWWorld::CellStore* mInterior = nullptr;
        // Set when building failed, so that we do not retry every frame for the same door.
        MWWorld::Ptr mFailedDoor;
        osg::Matrix mInteriorToExterior;
        osg::Vec3f mDoorwayCenter;
        osg::Vec3f mInwardNormal;
        float mDoorwayHalfWidth = 0.f;
        float mDoorwayOuterFace = 0.f;
        float mDoorwayInnerFace = 0.f;
    };
}

#endif
