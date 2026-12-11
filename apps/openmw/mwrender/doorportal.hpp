#ifndef OPENMW_MWRENDER_DOORPORTAL_H
#define OPENMW_MWRENDER_DOORPORTAL_H

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <osg/Matrix>
#include <osg/Vec3f>
#include <osg/Vec4f>
#include <osg/ref_ptr>

#include <components/esm/refid.hpp>
#include <components/vfs/pathutil.hpp>

#include "../mwworld/ptr.hpp"

namespace osg
{
    class MatrixTransform;
    class Group;
    class Node;
}

namespace Resource
{
    class ResourceSystem;
    class SceneManager;
}

namespace MWWorld
{
    class CellStore;
}

namespace MWRender
{
    /// How the space behind a door is lit and fogged: with its own sun, ambient and fog, not those of the space the
    /// player is in.
    struct DoorPortalLook
    {
        /// Towards the sun, in the far space's coordinates (w = 0).
        osg::Vec4f mSunPosition;
        osg::Vec4f mSunDiffuse;
        osg::Vec4f mSunSpecular;
        osg::Vec4f mAmbient;
        osg::Vec4f mFogColor;
        float mFogStart = 0.f;
        float mFogEnd = 1e6f;
        /// What the doorway shows where the far space has nothing to draw: the sky outdoors.
        osg::Vec4f mBackground;
    };

    /// A door lying in a floor or ceiling (a trapdoor, a hatch): it is climbed, not walked through, so it stays an
    /// ordinary load door.
    bool isFlatDoor(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door);

    /// How a seamless door swings open: load door models turn about their middle, which would leave the open leaf
    /// standing edge-on in the doorway, so they turn about one end of the leaf instead, like a hinged door.
    struct DoorSwing
    {
        /// +1 or -1: the way rot[2] goes from shut to open.
        float mSign = 1.f;
        /// The hinge, in the model's own (unscaled) coordinates.
        osg::Vec3f mHinge;
    };

    /// A seamless door's model drawn in place of one whose leaf is a single face: a vanilla two-sided door, fitted
    /// into the original's bounds by @a mLocal (in the original model's coordinates). Collision stays the original's.
    struct DoorModelSwap
    {
        VFS::Path::Normalized mModel;
        osg::Matrix mLocal;
    };

    /// The swap for door model @a original, if there is one (OPENMW_DOOR_PORTAL_SWAP=0 turns them all off).
    std::optional<DoorModelSwap> getDoorModelSwap(
        Resource::SceneManager& sceneManager, const VFS::Path::Normalized& original);

    /// Moves what was put under @a node into a transform by @a local.
    void wrapDoorModel(osg::Group& node, const osg::Matrix& local);

    /// "width,height,thickness,handle end,found|unknown" of a door model, for listing doors.
    std::string describeDoorModel(Resource::SceneManager& sceneManager, const VFS::Path::Normalized& model);

    /// The swing that, from shut, brings @a door's leaf towards @a point.
    DoorSwing getDoorSwing(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door, const osg::Vec3f& point);

    /// The swing @a door, standing open (as from a saved game), was opened with, if any.
    std::optional<DoorSwing> findDoorSwing(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door);

    /// Where @a door stands when turned to @a rotZ about the hinge of @a swing (its shut position when @a rotZ is its
    /// shut rotation).
    osg::Vec3f getSwungDoorPosition(const MWWorld::ConstPtr& door, const DoorSwing& swing, float rotZ);

    class Animation;
    class PortalLookCallback;

    /// Prototype of a "seamless door": draws the space behind a load door (a room seen from the street, the street
    /// seen from a room, or another room) through its doorway while the door stands open, without loading that space
    /// as an active cell.
    ///
    /// Technique (stencil portal in the main camera, no extra render passes). The two spaces meet at one plane with
    /// no thickness, the doorway's plane: the back face of this door's leaf, on which the far door's back face is
    /// laid. In front of it everything is the player's space, past it everything is the far space, clipped at it.
    ///  1. After the player's space is drawn, the doorway is marked in the stencil buffer: the shut door's mesh
    ///     squashed flat onto the plane, where the player's space is behind it. Seen from in the doorway, also a
    ///     frame around the door where the player's space has nothing close behind it (buildings are hollow past the
    ///     end of their walls). Neither is cut by the camera's near plane (depth clamp), so the doorway holds right
    ///     up to the eye.
    ///  2. Where marked, the far space's background colour is painted and depth pushed to the far plane.
    ///  3. The far space's objects (and land and sky, outdoors), lit by its own light, are drawn where marked.
    ///  4. The doorway's depth is written, which hides what the player's space draws later (water, particles).
    /// When the eye of the camera is already past the plane (a step ahead of the player, or behind them after they
    /// have walked through), the far space is drawn over the whole screen instead, except where the player's space
    /// is seen looking back through the door's shape.
    /// The proxy has no physics, scripts, AI or actors. It only exists in the main camera (Mask_DoorPortal).
    class DoorPortal
    {
    public:
        /// Makes the node of an exterior cell's land, in world coordinates, or null.
        using TerrainFactory = std::function<osg::ref_ptr<osg::Node>(ESM::RefId worldspace, int x, int y)>;

        DoorPortal(osg::Group* parent, Resource::ResourceSystem* resourceSystem, TerrainFactory terrainFactory);
        ~DoorPortal();

        /// Show the space behind the load door @a door: @a destination is the cell it leads to, @a farCells the cells
        /// to draw (the destination itself, or the exterior cells around the far door). Rebuilds only when the door or
        /// the destination changes.
        void set(
            const MWWorld::Ptr& door, MWWorld::CellStore* destination, const std::vector<MWWorld::CellStore*>& farCells);

        void clear();

        /// Forget the door without touching its node, e.g. because its cell is being unloaded.
        void onCellUnloaded(const MWWorld::CellStore* cell);

        /// The doorway is drawn through only while the door is open.
        void setOpen(bool open);
        bool isOpen() const { return mOpen; }

        void setLook(const DoorPortalLook& look);

        /// Plays the far space's actors standing idle.
        void update(float duration);

        /// The sky to draw through the doorway (turned like the far space), or none.
        void setSky(osg::Group* sky);

        bool isActive() const { return mRoot != nullptr; }
        const MWWorld::Ptr& getDoor() const { return mDoor; }
        MWWorld::CellStore* getDestination() const { return mDestination; }
        /// The door of the far space that stands in this one's doorway.
        const MWWorld::Ptr& getFarDoor() const { return mFarDoor; }

        /// Draws the far door in the far space, as it stands now (the one door of the doorway, seen from its other
        /// side), or hides it.
        void showFarDoor(bool show);

        /// Maps the far space's coordinates into the player's space (the transform applied to the proxy).
        const osg::Matrix& getFarToNear() const { return mFarToNear; }

        /// The doorway in the player's space: a point in the middle of the shut door at floor level, the horizontal
        /// direction through it into the far space, and half the width of the opening.
        const osg::Vec3f& getDoorwayCenter() const { return mDoorwayCenter; }
        const osg::Vec3f& getInwardNormal() const { return mInwardNormal; }
        float getDoorwayHalfWidth() const { return mDoorwayHalfWidth; }
        /// How far the shut door's near and far faces are from the doorway centre along the inward normal
        /// (negative and positive). Round organic doors are thick.
        float getDoorwayOuterFace() const { return mDoorwayOuterFace; }
        float getDoorwayInnerFace() const { return mDoorwayInnerFace; }
        /// How far past the doorway's plane the far space begins: between the two is the passage through the wall,
        /// which belongs to the player's space until they are through it.
        float getTunnelDepth() const { return mTunnelDepth; }

    private:
        bool build(const MWWorld::Ptr& door, MWWorld::CellStore& destination,
            const std::vector<MWWorld::CellStore*>& farCells);

        osg::ref_ptr<osg::Group> mParent;
        Resource::ResourceSystem* mResourceSystem;
        TerrainFactory mTerrainFactory;
        osg::ref_ptr<osg::Group> mRoot;
        osg::ref_ptr<PortalLookCallback> mLookCallback;
        osg::ref_ptr<osg::Group> mSky;
        osg::ref_ptr<osg::Group> mSkyRoot;
        osg::ref_ptr<osg::MatrixTransform> mFarDoorNode;
        /// The far space's actors, drawn in its own nodes (their cells are not in the scene: no AI, no physics).
        std::vector<std::unique_ptr<Animation>> mActors;
        bool mOpen = false;
        MWWorld::Ptr mDoor;
        MWWorld::Ptr mFarDoor;
        MWWorld::CellStore* mDestination = nullptr;
        // Set when building failed, so that we do not retry every frame for the same door.
        MWWorld::Ptr mFailedDoor;
        osg::Matrix mFarToNear;
        osg::Vec3f mDoorwayCenter;
        osg::Vec3f mInwardNormal;
        float mDoorwayHalfWidth = 0.f;
        float mDoorwayOuterFace = 0.f;
        float mDoorwayInnerFace = 0.f;
        float mTunnelDepth = 0.f;
    };
}

#endif
