#include "scene.hpp"

#include <atomic>
#include <chrono>
#include <fstream>
#include <algorithm>
#include <optional>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string_view>

#include <BulletCollision/CollisionDispatch/btCollisionObject.h>

#include <osg/Transform>
#include <osg/io_utils>
#include <osg/ref_ptr>

#include <components/esm3/loadregn.hpp>
#include <components/debug/debuglog.hpp>
#include <components/detournavigator/agentbounds.hpp>
#include <components/detournavigator/debug.hpp>
#include <components/detournavigator/heightfieldshape.hpp>
#include <components/detournavigator/navigator.hpp>
#include <components/detournavigator/updateguard.hpp>
#include <components/esm/esmterrain.hpp>
#include <components/esm/records.hpp>
#include <components/esm3/loadcell.hpp>
#include <components/loadinglistener/loadinglistener.hpp>
#include <components/misc/convert.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>
#include <components/terrain/terraingrid.hpp>
#include <components/vfs/pathutil.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/inputmanager.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/statemanager.hpp"
#include "../mwbase/world.hpp"



#include "../mwrender/animation.hpp"
#include "../mwrender/camera.hpp"
#include "../mwrender/doorportal.hpp"
#include "../mwrender/landmanager.hpp"
#include "../mwrender/postprocessor.hpp"
#include "../mwrender/renderingmanager.hpp"
#include "../mwrender/skyutil.hpp"

#include "../mwphysics/actor.hpp"
#include "../mwphysics/heightfield.hpp"
#include "../mwphysics/object.hpp"
#include "../mwphysics/physicssystem.hpp"

#include "../mwworld/actionteleport.hpp"

#include "cellpreloader.hpp"
#include "cellstore.hpp"
#include "cellvisitors.hpp"
#include "class.hpp"
#include "esmstore.hpp"
#include "localscripts.hpp"
#include "player.hpp"
#include "worldimp.hpp"

namespace
{
    using MWWorld::RotationOrder;

    osg::Quat makeActorOsgQuat(const ESM::Position& position)
    {
        return osg::Quat(position.rot[2], osg::Vec3(0, 0, -1));
    }

    osg::Quat makeInversedOrderObjectOsgQuat(const ESM::Position& position)
    {
        const float xr = position.rot[0];
        const float yr = position.rot[1];
        const float zr = position.rot[2];

        return osg::Quat(xr, osg::Vec3(-1, 0, 0)) * osg::Quat(yr, osg::Vec3(0, -1, 0))
            * osg::Quat(zr, osg::Vec3(0, 0, -1));
    }

    osg::Quat makeInverseNodeRotation(const MWWorld::Ptr& ptr)
    {
        const auto& pos = ptr.getRefData().getPosition();
        return ptr.getClass().isActor() ? makeActorOsgQuat(pos) : makeInversedOrderObjectOsgQuat(pos);
    }

    osg::Quat makeDirectNodeRotation(const MWWorld::Ptr& ptr)
    {
        const auto& pos = ptr.getRefData().getPosition();
        return ptr.getClass().isActor() ? makeActorOsgQuat(pos) : Misc::Convert::makeOsgQuat(pos);
    }

    osg::Quat makeNodeRotation(const MWWorld::Ptr& ptr, RotationOrder order)
    {
        if (order == RotationOrder::inverse)
            return makeInverseNodeRotation(ptr);
        return makeDirectNodeRotation(ptr);
    }

    void setNodeRotation(const MWWorld::Ptr& ptr, MWRender::RenderingManager& rendering, const osg::Quat& rotation)
    {
        if (ptr.getRefData().getBaseNode())
            rendering.rotateObject(ptr, rotation);
    }

    VFS::Path::Normalized getModel(const MWWorld::Ptr& ptr)
    {
        if (Misc::ResourceHelpers::isHiddenMarker(ptr.getCellRef().getRefId()))
            return {};
        return ptr.getClass().getCorrectedModel(ptr);
    }

    // Null node meant to distinguish objects that aren't in the scene from paged objects
    // TODO: find a more clever way to make paging exclusion more reliable?
    static osg::ref_ptr<SceneUtil::PositionAttitudeTransform> pagedNode = new SceneUtil::PositionAttitudeTransform;

    void addObject(const MWWorld::Ptr& ptr, const MWWorld::World& world, const std::vector<ESM::RefNum>& pagedRefs,
        MWPhysics::PhysicsSystem& physics, MWRender::RenderingManager& rendering)
    {
        if (ptr.getRefData().getBaseNode() || physics.getActor(ptr))
        {
            Log(Debug::Warning) << "Warning: Tried to add " << ptr.getCellRef().getRefId() << " to the scene twice";
            return;
        }

        const VFS::Path::Normalized model = getModel(ptr);
        const auto rotation = makeDirectNodeRotation(ptr);

        ESM::RefNum refnum = ptr.getCellRef().getRefNum();
        if (!refnum.hasContentFile() || !std::binary_search(pagedRefs.begin(), pagedRefs.end(), refnum))
            ptr.getClass().insertObjectRendering(ptr, model, rendering);
        else
            ptr.getRefData().setBaseNode(pagedNode);
        setNodeRotation(ptr, rendering, rotation);

        if (ptr.getClass().useAnim())
            MWBase::Environment::get().getMechanicsManager()->add(ptr);

        if (ptr.getClass().isActor())
            rendering.addWaterRippleEmitter(ptr);

        // Restore effect particles
        world.applyLoopingParticles(ptr);

        if (!model.empty())
            ptr.getClass().insertObject(ptr, model, rotation, physics);
        else
            ptr.getClass().insertObjectWithoutModel(ptr);

        MWBase::Environment::get().getLuaManager()->objectAddedToScene(ptr);
    }

    void addObject(const MWWorld::Ptr& ptr, const MWWorld::World& world, const MWPhysics::PhysicsSystem& physics,
        float& lowestPoint, bool isInterior, DetourNavigator::Navigator& navigator,
        const DetourNavigator::UpdateGuard* navigatorUpdateGuard = nullptr)
    {
        if (const auto object = physics.getObject(ptr))
        {
            // Find the lowest point of this collision object in world space from its AABB if interior
            // this point is used to determine the infinite fall cutoff from lowest point in the cell
            if (isInterior)
            {
                btVector3 aabbMin;
                btVector3 aabbMax;
                const auto transform = object->getTransform();
                object->getShapeInstance()->mCollisionShape->getAabb(transform, aabbMin, aabbMax);
                lowestPoint = std::min(lowestPoint, static_cast<float>(aabbMin.z()));
            }

            const DetourNavigator::ObjectTransform objectTransform{ ptr.getRefData().getPosition(),
                ptr.getCellRef().getScale() };

            if (ptr.getClass().isDoor() && !ptr.getCellRef().getTeleport())
            {
                btVector3 aabbMin;
                btVector3 aabbMax;
                object->getShapeInstance()->mCollisionShape->getAabb(btTransform::getIdentity(), aabbMin, aabbMax);

                const auto center = (aabbMax + aabbMin) * 0.5f;

                const auto distanceFromDoor = world.getMaxActivationDistance() * 0.5f;
                const auto toPoint = aabbMax.x() - aabbMin.x() < aabbMax.y() - aabbMin.y()
                    ? btVector3(distanceFromDoor, 0, 0)
                    : btVector3(0, distanceFromDoor, 0);

                const auto transform = object->getTransform();
                const btTransform closedDoorTransform(
                    Misc::Convert::makeBulletQuaternion(ptr.getCellRef().getPosition()), transform.getOrigin());

                const auto start = Misc::Convert::makeOsgVec3f(closedDoorTransform(center + toPoint));
                const auto startPoint = physics.castRay(start, start - osg::Vec3f(0, 0, 1000), { ptr }, {},
                    MWPhysics::CollisionType_World | MWPhysics::CollisionType_HeightMap
                        | MWPhysics::CollisionType_Water);
                const auto connectionStart = startPoint.mHit ? startPoint.mHitPos : start;

                const auto end = Misc::Convert::makeOsgVec3f(closedDoorTransform(center - toPoint));
                const auto endPoint = physics.castRay(end, end - osg::Vec3f(0, 0, 1000), { ptr }, {},
                    MWPhysics::CollisionType_World | MWPhysics::CollisionType_HeightMap
                        | MWPhysics::CollisionType_Water);
                const auto connectionEnd = endPoint.mHit ? endPoint.mHitPos : end;

                navigator.addObject(DetourNavigator::ObjectId(object),
                    DetourNavigator::DoorShapes(
                        object->getShapeInstance(), objectTransform, connectionStart, connectionEnd),
                    transform, navigatorUpdateGuard);
            }
            else if (object->getShapeInstance()->mVisualCollisionType == Resource::VisualCollisionType::None)
            {
                navigator.addObject(DetourNavigator::ObjectId(object),
                    DetourNavigator::ObjectShapes(object->getShapeInstance(), objectTransform), object->getTransform(),
                    navigatorUpdateGuard);
            }
        }
        else if (physics.getActor(ptr))
        {
            const DetourNavigator::AgentBounds agentBounds = world.getPathfindingAgentBounds(ptr);
            if (!navigator.addAgent(agentBounds))
                Log(Debug::Warning) << "Agent bounds are not supported by navigator for " << ptr.toString() << ": "
                                    << agentBounds;
        }
    }

    struct InsertVisitor
    {
        MWWorld::CellStore& mCell;
        Loading::Listener* mLoadingListener;

        std::vector<MWWorld::Ptr> mToInsert;

        InsertVisitor(MWWorld::CellStore& cell, Loading::Listener* loadingListener);

        bool operator()(const MWWorld::Ptr& ptr);

        template <class AddObject>
        void insert(AddObject&& addObject);
    };

    InsertVisitor::InsertVisitor(MWWorld::CellStore& cell, Loading::Listener* loadingListener)
        : mCell(cell)
        , mLoadingListener(loadingListener)
    {
    }

    bool InsertVisitor::operator()(const MWWorld::Ptr& ptr)
    {
        // do not insert directly as we can't modify the cell from within the visitation
        // CreatureLevList::insertObjectRendering may spawn a new creature
        mToInsert.push_back(ptr);
        return true;
    }

    template <class AddObject>
    void InsertVisitor::insert(AddObject&& addObject)
    {
        for (MWWorld::Ptr& ptr : mToInsert)
        {
            if (!ptr.mRef->isDeleted() && ptr.getRefData().isEnabled())
            {
                try
                {
                    addObject(ptr);
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Error) << "failed to render '" << ptr.getCellRef().getRefId() << "': " << e.what();
                }
            }

            if (mLoadingListener != nullptr)
                mLoadingListener->increaseProgress(1);
        }
    }

    int getCellPositionDistanceToOrigin(const std::pair<int, int>& cellPosition)
    {
        return std::abs(cellPosition.first) + std::abs(cellPosition.second);
    }

    bool isCellInCollection(ESM::ExteriorCellLocation cellIndex, MWWorld::Scene::CellStoreCollection& collection)
    {
        for (auto* cell : collection)
        {
            assert(cell->getCell()->isExterior());
            if (cellIndex == cell->getCell()->getExteriorCellLocation())
                return true;
        }
        return false;
    }

    bool removeFromSorted(ESM::RefNum refNum, std::vector<ESM::RefNum>& pagedRefs)
    {
        const auto it = std::lower_bound(pagedRefs.begin(), pagedRefs.end(), refNum);
        if (it == pagedRefs.end() || *it != refNum)
            return false;
        pagedRefs.erase(it);
        return true;
    }

    template <class Function>
    void iterateOverCellsAround(int cellX, int cellY, int range, Function&& f)
    {
        for (int x = cellX - range, lastX = cellX + range; x <= lastX; ++x)
            for (int y = cellY - range, lastY = cellY + range; y <= lastY; ++y)
                f(x, y);
    }

    void sortCellsToLoad(int centerX, int centerY, std::vector<std::pair<int, int>>& cells)
    {
        const auto getDistanceToPlayerCell = [&](const std::pair<int, int>& cellPosition) {
            return std::abs(cellPosition.first - centerX) + std::abs(cellPosition.second - centerY);
        };

        const auto getCellPositionPriority = [&](const std::pair<int, int>& cellPosition) {
            return std::make_pair(getDistanceToPlayerCell(cellPosition), getCellPositionDistanceToOrigin(cellPosition));
        };

        std::sort(cells.begin(), cells.end(), [&](const std::pair<int, int>& lhs, const std::pair<int, int>& rhs) {
            return getCellPositionPriority(lhs) < getCellPositionPriority(rhs);
        });
    }
}

namespace MWWorld
{
    void Scene::removeFromPagedRefs(const Ptr& ptr)
    {
        ESM::RefNum refnum = ptr.getCellRef().getRefNum();
        if (refnum.hasContentFile() && removeFromSorted(refnum, mPagedRefs))
        {
            if (!ptr.getRefData().getBaseNode())
                return;
            ptr.getClass().insertObjectRendering(ptr, getModel(ptr), mRendering);
            setNodeRotation(ptr, mRendering, makeNodeRotation(ptr, RotationOrder::direct));
            reloadTerrain();
        }
    }

    bool Scene::isPagedRef(const Ptr& ptr) const
    {
        return ptr.getRefData().getBaseNode() == pagedNode.get();
    }

    void Scene::updateObjectRotation(const Ptr& ptr, RotationOrder order)
    {
        const auto rot = makeNodeRotation(ptr, order);
        setNodeRotation(ptr, mRendering, rot);
        mPhysics->updateRotation(ptr, rot);
    }

    void Scene::updateObjectScale(const Ptr& ptr)
    {
        float scale = ptr.getCellRef().getScale();
        osg::Vec3f scaleVec(scale, scale, scale);
        ptr.getClass().adjustScale(ptr, scaleVec, true);
        mRendering.scaleObject(ptr, scaleVec);
        mPhysics->updateScale(ptr);
    }

    void Scene::update(float duration)
    {
        if (mChangeCellGridRequest.has_value())
        {
            changeCellGrid(mChangeCellGridRequest->mPosition, mChangeCellGridRequest->mCellIndex,
                mChangeCellGridRequest->mChangeEvent);
            mChangeCellGridRequest.reset();
        }

        mPreloader->updateCache(mRendering.getReferenceTime());
        preloadCells(duration);
        runDoorPortalDebug();
        if (mPortalWalkFrames > 0 && std::getenv("OPENMW_DOOR_PORTAL_DEBUG") != nullptr)
        {
            // What the last frames after a walk-through drew from (the camera is from the frame before this one).
            --mPortalWalkFrames;
            const SceneUtil::PositionAttitudeTransform* base = mWorld.getPlayerPtr().getRefData().getBaseNode();
            Log(Debug::Info) << "DoorPortal debug: after walking through: camera "
                             << mRendering.getCamera()->getPosition() << ", base node "
                             << (base ? base->getPosition() : osg::Vec3f()) << ", player "
                             << mWorld.getPlayerPtr().getRefData().getPosition().asVec3() << ", cell grid request "
                             << mChangeCellGridRequest.has_value();
        }
        updateDoorPortal(duration);
    }

    namespace
    {
        // Debug runs: frames since start, and the frame of the last walk through a door.
        int sDebugFrame = 0;
        int sDebugWalkFrame = -1;
        std::optional<std::pair<osg::Vec3f, osg::Vec3f>> sDebugPose;
        // OPENMW_DOOR_PORTAL_POSES: several poses, taken one after another.
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> sDebugPoses;
        CellStore* sDebugPoseCell = nullptr;
        ESM::Position sDebugPoseStart;
        bool sDebugWalking = false;

        bool isDoorPortalEnabled()
        {
            // OPENMW_DOOR_PORTAL=0 turns the prototype off, e.g. to compare screenshots.
            static const bool enabled = [] {
                const char* value = std::getenv("OPENMW_DOOR_PORTAL");
                return value == nullptr || std::string_view(value) != "0";
            }();
            return enabled;
        }

        float getDoorPortalSetting(const char* name, float defaultValue)
        {
            const char* value = std::getenv(name);
            return value != nullptr ? static_cast<float>(std::atof(value)) : defaultValue;
        }
    }

    bool isDoorPortalDebugWalking()
    {
        return sDebugWalking;
    }

    namespace
    {
        int sCaptureRequest = 0;
    }

    int takeDoorPortalCaptureRequest()
    {
        const int frames = sCaptureRequest;
        sCaptureRequest = 0;
        return frames;
    }

    std::vector<CellStore*> Scene::getPortalFarCells(const Ptr& door, CellStore& destination)
    {
        if (!destination.getCell()->isExterior())
            return { &destination };
        // The street around the far door: the cell of the spot the door leads to and the eight around it.
        const osg::Vec3f arrival = door.getCellRef().getDoorDest().asVec3();
        const ESM::RefId worldspace = destination.getCell()->getWorldSpace();
        const ESM::ExteriorCellLocation center
            = ESM::positionToExteriorCellLocation(arrival.x(), arrival.y(), worldspace);
        std::vector<CellStore*> cells;
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy)
                cells.push_back(&mWorld.getWorldModel().getExterior(
                    ESM::ExteriorCellLocation(center.mX + dx, center.mY + dy, worldspace)));
        return cells;
    }

    void Scene::runDoorPortalDebug()
    {
        static const bool debug = std::getenv("OPENMW_DOOR_PORTAL_DEBUG") != nullptr;
        if (!debug)
            return;
        const int frame = ++sDebugFrame;
        // A run with no input is idle: without this, a slow one ends up in the vanity camera, circling the player.
        MWBase::Environment::get().getInputManager()->resetIdleTime();
        // OPENMW_DOOR_PORTAL_HOUR="22" and OPENMW_DOOR_PORTAL_WEATHER="4" (0 clear .. 9 blizzard) set the time of day
        // and the current region's weather, both without a transition.
        if (frame == 60)
        {
            if (const char* hour = std::getenv("OPENMW_DOOR_PORTAL_HOUR"))
            {
                const float current = mWorld.getTimeStamp().getHour();
                const float target = static_cast<float>(std::atof(hour));
                mWorld.advanceTime(std::fmod(target - current + 24.f, 24.f), false);
            }
            if (const char* weather = std::getenv("OPENMW_DOOR_PORTAL_WEATHER"))
            {
                const ESM::RefId region = mWorld.getPlayerPtr().getCell()->getCell()->getRegion();
                mWorld.changeWeather(region, ESM::Weather::indexToRefId(std::atoi(weather)));
                mWorld.advanceTime(0, false);
            }
        }
        // OPENMW_DOOR_PORTAL_SNAP="N" puts the player in front of the N-th closest seamless door, and
        // OPENMW_DOOR_PORTAL_OPEN=1 opens it.
        if (frame == 180)
        {
            if (const char* snap = std::getenv("OPENMW_DOOR_PORTAL_SNAP"))
            {
                const osg::Vec3f playerPos = mWorld.getPlayerPtr().getRefData().getPosition().asVec3();
                // OPENMW_DOOR_PORTAL_SNAPMODEL="velothi" only counts doors whose model has that in its path.
                const char* modelFilter = std::getenv("OPENMW_DOOR_PORTAL_SNAPMODEL");
                std::vector<std::pair<float, Ptr>> doors;
                for (CellStore* cellStore : mActiveCells)
                {
                    cellStore->forEachType<ESM::Door>([&](const Ptr& door) {
                        if (modelFilter != nullptr
                            && door.getClass().getCorrectedModel(door).value().find(modelFilter) == std::string::npos)
                            return true;
                        if (door.getRefData().getBaseNode() != nullptr && mWorld.isSeamlessDoor(door)
                            && !door.getCellRef().isLocked() && door.getCellRef().getTrap().empty())
                            doors.emplace_back((door.getRefData().getPosition().asVec3() - playerPos).length2(), door);
                        return true;
                    });
                }
                std::sort(
                    doors.begin(), doors.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
                const std::size_t index = static_cast<std::size_t>(std::atoi(snap));
                if (index < doors.size())
                {
                    const Ptr& door = doors[index].second;
                    CellStore* destination = mWorld.getWorldModel().findCell(door.getCellRef().getDestCell());
                    if (destination != nullptr)
                        mRendering.setDoorPortal(door, destination, getPortalFarCells(door, *destination));
                    const MWRender::DoorPortal& portal = mRendering.getDoorPortal();
                    if (portal.isActive() && portal.getDoor() == door)
                    {
                        const osg::Vec3f inward = portal.getInwardNormal();
                        const osg::Vec3f spot
                            = portal.getDoorwayCenter() - inward * 260.f + osg::Vec3f(0, 0, 40.f);
                        const osg::Vec3f rot(0, 0, std::atan2(inward.x(), inward.y()));
                        // OPENMW_DOOR_PORTAL_POSE="side across yaw pitch" then stands the player in the doorway, once
                        // the door has swung open: that far through it and across it, turned and tilted by those
                        // degrees.
                        float side = 0, across = 0, yaw = 0, pitch = 0;
                        if (const char* pose = std::getenv("OPENMW_DOOR_PORTAL_POSE");
                            pose != nullptr && std::sscanf(pose, "%f %f %f %f", &side, &across, &yaw, &pitch) == 4)
                        {
                            const osg::Vec3f lateral = osg::Vec3f(0, 0, 1) ^ inward;
                            sDebugPose = { portal.getDoorwayCenter() + inward * side + lateral * across
                                    + osg::Vec3f(0, 0, 2.f),
                                osg::Vec3f(osg::DegreesToRadians(pitch), 0, rot.z() + osg::DegreesToRadians(yaw)) };
                        }
                        // OPENMW_DOOR_PORTAL_POSES="side across yaw pitch;..." takes those poses in turn, from
                        // frame 420 on, 40 frames each (shots: start 450, every 40).
                        if (const char* poses = std::getenv("OPENMW_DOOR_PORTAL_POSES"))
                        {
                            const osg::Vec3f lateral = osg::Vec3f(0, 0, 1) ^ inward;
                            std::string_view rest(poses);
                            while (!rest.empty())
                            {
                                const std::size_t end = std::min(rest.find(';'), rest.size());
                                const std::string one(rest.substr(0, end));
                                if (std::sscanf(one.c_str(), "%f %f %f %f", &side, &across, &yaw, &pitch) == 4)
                                    sDebugPoses.emplace_back(
                                        portal.getDoorwayCenter() + inward * side + lateral * across
                                            + osg::Vec3f(0, 0, 2.f),
                                        osg::Vec3f(
                                            osg::DegreesToRadians(pitch), 0, rot.z() + osg::DegreesToRadians(yaw)));
                                rest.remove_prefix(std::min(end + 1, rest.size()));
                            }
                        }
                        const Ptr player = mWorld.getPlayerPtr();
                        mWorld.rotateObject(player, rot);
                        mWorld.moveObject(player, spot);
                        Log(Debug::Info) << "DoorPortal debug: snapped to door " << index << " of " << doors.size()
                                         << " (" << door.getCellRef().getRefId() << " to "
                                         << door.getCellRef().getDestCell() << ") at " << spot;
                        if (std::getenv("OPENMW_DOOR_PORTAL_OPEN") != nullptr && mWorld.isDoorShut(door))
                            mWorld.activateDoor(door);
                    }
                }
                else
                    Log(Debug::Warning) << "DoorPortal debug: only " << doors.size() << " doors to snap to";
            }
            // OPENMW_DOOR_PORTAL_TELEPORT="x y z yaw" puts the player there once the scene has settled.
            if (const char* target = std::getenv("OPENMW_DOOR_PORTAL_TELEPORT"))
            {
                float x = 0, y = 0, z = 0, yaw = 0;
                if (std::sscanf(target, "%f %f %f %f", &x, &y, &z, &yaw) == 4)
                {
                    const Ptr player = mWorld.getPlayerPtr();
                    mWorld.rotateObject(player, osg::Vec3f(0, 0, osg::DegreesToRadians(yaw)));
                    mWorld.moveObject(player, osg::Vec3f(x, y, z));
                }
            }
        }
        if (frame == 420 && sDebugPose)
        {
            const Ptr player = mWorld.getPlayerPtr();
            mWorld.rotateObject(player, sDebugPose->second);
            mWorld.moveObject(player, sDebugPose->first);
            Log(Debug::Info) << "DoorPortal debug: posed at " << sDebugPose->first;
        }
        // Each pose is given in the space the run started in: go back there first if the last pose walked through.
        if (frame >= 415 && (frame - 415) % 40 == 0 && static_cast<std::size_t>((frame - 415) / 40) < sDebugPoses.size())
        {
            const Ptr player = mWorld.getPlayerPtr();
            if (sDebugPoseCell == nullptr)
            {
                sDebugPoseCell = player.getCell();
                sDebugPoseStart = player.getRefData().getPosition();
            }
            else if (player.getCell() != sDebugPoseCell)
                mWorld.changeToCell(sDebugPoseCell->getCell()->getId(), sDebugPoseStart, true);
        }
        if (frame >= 420 && (frame - 420) % 40 == 0 && static_cast<std::size_t>((frame - 420) / 40) < sDebugPoses.size())
        {
            const std::size_t index = static_cast<std::size_t>((frame - 420) / 40);
            const auto& pose = sDebugPoses[index];
            const Ptr player = mWorld.getPlayerPtr();
            const MWRender::DoorPortal& portal = mRendering.getDoorPortal();
            // OPENMW_DOOR_PORTAL_NOWALK: nobody is carried through the doorway (debug: an eye past its plane).
            if (std::getenv("OPENMW_DOOR_PORTAL_NOWALK") == nullptr && portal.isActive()
                && (pose.first - portal.getDoorwayCenter()) * portal.getInwardNormal() > portal.getTunnelDepth())
            {
                // Past the doorway's plane: the same spot in the far space.
                const osg::Matrix nearToFar = osg::Matrix::inverse(portal.getFarToNear());
                const osg::Vec3f position = pose.first * nearToFar;
                const float yaw = pose.second.z();
                const osg::Vec3f forward
                    = osg::Matrix::transform3x3(osg::Vec3f(std::sin(yaw), std::cos(yaw), 0.f), nearToFar);
                ESM::Position destination;
                for (int i = 0; i < 3; ++i)
                    destination.pos[i] = position[i];
                destination.rot[0] = pose.second.x();
                destination.rot[1] = 0.f;
                destination.rot[2] = std::atan2(forward.x(), forward.y());
                mPendingPortalWalk = PendingPortalWalk{ portal.getDoor().getCellRef().getDestCell(), destination };
            }
            else
            {
                mWorld.rotateObject(player, pose.second);
                mWorld.moveObject(player, pose.first);
            }
            Log(Debug::Info) << "DoorPortal debug: pose " << index << " at " << pose.first;
        }
        // OPENMW_DOOR_PORTAL_TURN="N" turns the player around N frames after each walk through a door, to look back
        // through it (and walk back out, if they keep walking).
        if (const char* turn = std::getenv("OPENMW_DOOR_PORTAL_TURN");
            turn != nullptr && sDebugWalkFrame >= 0 && frame == sDebugWalkFrame + std::atoi(turn))
        {
            const Ptr player = mWorld.getPlayerPtr();
            osg::Vec3f rot = player.getRefData().getPosition().asRotationVec3();
            rot.z() += osg::PIf;
            mWorld.rotateObject(player, rot);
        }
        // OPENMW_DOOR_PORTAL_DUMPDOORS="file.csv" lists every door record's model with its measurements.
        if (frame == 30)
        {
            if (const char* dump = std::getenv("OPENMW_DOOR_PORTAL_DUMPDOORS"))
            {
                std::ofstream file(dump);
                file << "id,name,model,width,height,thickness,handle end,handle,leaf thickness,back share\n";
                Resource::SceneManager& sceneManager = *mRendering.getResourceSystem()->getSceneManager();
                for (const ESM::Door& door : mWorld.getStore().get<ESM::Door>())
                {
                    if (door.mModel.empty())
                        continue;
                    std::string name = door.mName;
                    std::replace(name.begin(), name.end(), ',', ' ');
                    const VFS::Path::Normalized model = Misc::ResourceHelpers::correctMeshPath(
                        door.mModel.getNormalized());
                    file << door.mId.toDebugString() << "," << name << "," << model.value() << ","
                         << MWRender::describeDoorModel(sceneManager, model) << "\n";
                }
                Log(Debug::Info) << "DoorPortal debug: listed the doors in " << dump;
            }
        }
        // OPENMW_DOOR_PORTAL_WALK="start frames" walks the player forward on those frames, with no input.
        if (const char* walk = std::getenv("OPENMW_DOOR_PORTAL_WALK"))
        {
            int start = 0, frames = 0;
            if (std::sscanf(walk, "%d %d", &start, &frames) == 2)
                sDebugWalking = frame >= start && frame < start + frames;
        }
        // OPENMW_DOOR_PORTAL_SHOTS="prefix start every count" saves the view (without the GUI) every few frames as
        // prefix_N.jpg, then quits the game. The window needn't be in front.
        if (const char* shots = std::getenv("OPENMW_DOOR_PORTAL_SHOTS"))
        {
            char prefix[512] = {};
            int start = 0, every = 1, count = 0;
            if (std::sscanf(shots, "%511s %d %d %d", prefix, &start, &every, &count) == 4 && every > 0
                && frame >= start && (frame - start) % every == 0)
            {
                const int index = (frame - start) / every + 1;
                if (index <= count)
                {
                    const std::vector<char> jpeg = mWorld.screenshot(1600, 900);
                    std::ofstream file(std::string(prefix) + "_" + std::to_string(index) + ".jpg", std::ios::binary);
                    file.write(jpeg.data(), static_cast<std::streamsize>(jpeg.size()));
                    Log(Debug::Info) << "DoorPortal debug: shot " << index << " at frame " << frame;
                }
                else if (index == count + 1)
                    MWBase::Environment::get().getStateManager()->requestQuit();
            }
        }
        if (frame % 120 == 0)
        {
            const ESM::Position& pos = mWorld.getPlayerPtr().getRefData().getPosition();
            Log(Debug::Info) << "DoorPortal debug: player at " << pos.pos[0] << " " << pos.pos[1] << " " << pos.pos[2]
                             << " yaw " << osg::RadiansToDegrees(pos.rot[2]);
        }
    }

    namespace
    {
        bool isOutdoors(const Ptr& door)
        {
            const MWWorld::Cell& cell = *door.getCell()->getCell();
            return cell.isExterior() || cell.isQuasiExterior();
        }

        /// A doorway has two door objects, one each side; one of them is the door, the other follows it. The street
        /// side's is the door (it swings out into the street), or, between two interiors, the one in the cell that
        /// sorts first.
        bool isMasterDoor(const Ptr& door, const Ptr& other)
        {
            if (other.isEmpty())
                return true;
            if (isOutdoors(door) != isOutdoors(other))
                return isOutdoors(door);
            const ESM::RefId& cell = door.getCell()->getCell()->getId();
            const ESM::RefId& otherCell = other.getCell()->getCell()->getId();
            if (cell != otherCell)
                return cell < otherCell;
            return door.getCellRef().getPosition().pos[0] < other.getCellRef().getPosition().pos[0];
        }
    }

    void Scene::setPlayerPassingDoorway(bool passing)
    {
        if (MWPhysics::Actor* actor = mPhysics->getActor(mWorld.getPlayerPtr()))
            actor->setPassingDoorway(passing);
    }

    void Scene::hidePortalDoor(const Ptr& door)
    {
        if (door == mPortalHiddenDoor)
            return;
        if (!mPortalHiddenDoor.isEmpty() && mPortalHiddenDoor.getRefData().getBaseNode() != nullptr)
            mPortalHiddenDoor.getRefData().getBaseNode()->setNodeMask(mPortalHiddenDoorMask);
        mPortalHiddenDoor = Ptr();
        if (door.isEmpty() || door.getRefData().getBaseNode() == nullptr)
            return;
        mPortalHiddenDoor = door;
        mPortalHiddenDoorMask = door.getRefData().getBaseNode()->getNodeMask();
        door.getRefData().getBaseNode()->setNodeMask(0u);
    }

    void Scene::updateDoorPortal(float duration)
    {
        constexpr float maxDistance = 2048.f;

        mPortalCooldown = std::max(0.f, mPortalCooldown - duration);

        if (!isDoorPortalEnabled() || mCurrentCell == nullptr)
        {
            hidePortalDoor(Ptr());
            setPlayerPassingDoorway(false);
            mRendering.setDoorPortal(Ptr(), nullptr, {});
            return;
        }

        // The closest open seamless door, else the closest one: outdoors a house's, indoors the way out or into the
        // next room. An open door keeps its portal, so that it is never a hole.
        const osg::Vec3f playerPos = mWorld.getPlayerPtr().getRefData().getPosition().asVec3();
        Ptr closestDoor;
        Ptr closestOpenDoor;
        float closestDistance = maxDistance * maxDistance;
        float closestOpenDistance = maxDistance * maxDistance;
        for (CellStore* cellStore : mActiveCells)
        {
            cellStore->forEachType<ESM::Door>([&](const Ptr& door) {
                if (!door.getCellRef().getTeleport() || door.getRefData().getBaseNode() == nullptr)
                    return true;
                const float distance = (door.getRefData().getPosition().asVec3() - playerPos).length2();
                if (distance >= closestDistance && distance >= closestOpenDistance)
                    return true;
                if (!mWorld.isSeamlessDoor(door))
                    return true;
                if (distance < closestDistance)
                {
                    closestDistance = distance;
                    closestDoor = door;
                }
                if (distance < closestOpenDistance && !mWorld.isDoorShut(door))
                {
                    closestOpenDistance = distance;
                    closestOpenDoor = door;
                }
                return true;
            });
        }
        if (!closestOpenDoor.isEmpty())
            closestDoor = closestOpenDoor;

        CellStore* destination = nullptr;
        std::vector<CellStore*> farCells;
        if (!closestDoor.isEmpty())
        {
            const MWRender::DoorPortal& current = mRendering.getDoorPortal();
            if (closestDoor == current.getDoor())
                destination = current.getDestination();
            else
            {
                destination = mWorld.getWorldModel().findCell(closestDoor.getCellRef().getDestCell());
                if (destination != nullptr)
                    farCells = getPortalFarCells(closestDoor, *destination);
            }
        }
        if (destination == nullptr)
            closestDoor = Ptr();
        if (!(closestDoor == mRendering.getDoorPortal().getDoor()))
        {
            hidePortalDoor(Ptr());
            mPortalMasterTurn = DoorState::Idle;
        }
        mRendering.setDoorPortal(closestDoor, destination, farCells);

        const MWRender::DoorPortal& portal = mRendering.getDoorPortal();
        if (!portal.isActive())
        {
            hidePortalDoor(Ptr());
            setPlayerPassingDoorway(false);
            mWorld.shutSeamlessDoorsBut(Ptr(), Ptr());
            mPortalLastDoor = Ptr();
            return;
        }

        const Ptr& door = portal.getDoor();
        const Ptr& farDoor = portal.getFarDoor();
        const bool nearIsMaster = isMasterDoor(door, farDoor);
        const Ptr& master = nearIsMaster ? door : farDoor;
        const Ptr& follower = nearIsMaster ? farDoor : door;

        if (!nearIsMaster)
        {
            // Inside: the player opens and shuts the street door through this side's one. The street's cell isn't
            // active, so the street door is turned from here, swinging out into the street.
            const DoorState asked = door.getClass().getDoorState(door);
            if (asked != DoorState::Idle)
                mPortalMasterTurn = asked;
            if (mPortalMasterTurn != DoorState::Idle
                && mWorld.stepDoorTurn(
                    master, mPortalMasterTurn, duration, follower.getCellRef().getDoorDest().asVec3()))
                mPortalMasterTurn = DoorState::Idle;
        }
        else
            mPortalMasterTurn = DoorState::Idle;

        const bool open = !mWorld.isDoorShut(master);
        mRendering.setDoorPortalOpen(open);
        // The other side's door stands open while the doorway is, out of the way (swung away from its own space)
        // and hidden: the far side's door, drawn through the doorway, is the one door seen.
        if (!follower.isEmpty())
        {
            const osg::Vec3f followerPos = follower.getCellRef().getPosition().asVec3();
            mWorld.setDoorOpenAt(
                follower, open, followerPos * 2.f - follower.getCellRef().getDoorDest().asVec3());
        }
        hidePortalDoor(open && !nearIsMaster ? follower : Ptr());
        mRendering.showDoorPortalFarDoor(!nearIsMaster);
        // No other doorway stays open with nothing behind it.
        mWorld.shutSeamlessDoorsBut(master, follower);

        const CellStore* far = portal.getDestination();
        if (far->getCell()->isExterior() || far->getCell()->isQuasiExterior())
        {
            osg::Vec3f sunDirection;
            const MWRender::WeatherResult weather = mWorld.getExteriorLight(sunDirection);
            mRendering.setDoorPortalLook(mRendering.makeExteriorPortalLook(weather, sunDirection));
        }
        else
            mRendering.setDoorPortalLook(mRendering.makeInteriorPortalLook(*far->getCell()));

        if (!(door == mPortalLastDoor))
        {
            // Measured from where the player stands now: no walk through starts until they move towards the door.
            mPortalLastDoor = door;
            const osg::Vec3f offset = playerPos - portal.getDoorwayCenter();
            mPortalLastSide = offset * portal.getInwardNormal() - portal.getTunnelDepth();
        }
        walkThroughDoorPortal(open);
    }

    void Scene::walkThroughDoorPortal(bool open)
    {
        // Within this of the door plane, in the doorway of an open door, the player walks through walls: the
        // building's shell often closes the doorway right behind the door.
        static const float passDistance = getDoorPortalSetting("OPENMW_DOOR_PORTAL_PASS", 64.f);
        // The player is carried to the far side once this close to the door plane (within a step, so that the
        // doorway still fills the view), and comes out this far past the far door's plane.
        static const float crossDistance = getDoorPortalSetting("OPENMW_DOOR_PORTAL_CROSS", 2.f);
        static const bool debug = std::getenv("OPENMW_DOOR_PORTAL_DEBUG") != nullptr;

        const MWRender::DoorPortal& portal = mRendering.getDoorPortal();
        const Ptr player = mWorld.getPlayerPtr();
        const ESM::Position& playerPos = player.getRefData().getPosition();
        const osg::Vec3f offset = playerPos.asVec3() - portal.getDoorwayCenter();
        const osg::Vec3f lateral = osg::Vec3f(0, 0, 1) ^ portal.getInwardNormal();
        // Measured from the far end of the passage through the wall: the player is carried over there.
        const float side = offset * portal.getInwardNormal() - portal.getTunnelDepth();
        const float lastSide = mPortalLastSide;
        mPortalLastSide = side;
        const bool inDoorway
            = std::abs(offset * lateral) <= portal.getDoorwayHalfWidth() && std::abs(offset.z()) <= 128.f;

        const bool passing = open && inDoorway && std::abs(side) < passDistance;
        setPlayerPassingDoorway(passing);

        // While passing through the walls, keep the player's body inside the doorway: walking along the wall
        // there would take them into it, and out of the building when the walls catch them again.
        if (passing)
        {
            const float radius = mPhysics->getHalfExtents(player).x();
            const float limit = std::max(0.f, portal.getDoorwayHalfWidth() - radius);
            const float across = offset * lateral;
            // Moving the player throws away that frame's walk: with no slack, rounding kept them a hair past the
            // limit after each move, and moved them back every frame, so that they could not move at all.
            if (std::abs(across) > limit + 1.f)
            {
                const osg::Vec3f inside = playerPos.asVec3() - lateral * (across - std::copysign(limit, across));
                mWorld.moveObject(player, inside);
            }
        }

        if (debug && inDoorway && std::abs(side) < 150.f && side != lastSide)
            Log(Debug::Info) << "DoorPortal debug: in the doorway, side " << side << " across " << offset * lateral;

        // Stepping onto the door plane, towards the far space.
        if (!open || !inDoorway || mPortalCooldown > 0.f || side < -crossDistance || lastSide >= -crossDistance)
            return;

        if (std::getenv("OPENMW_DOOR_PORTAL_NOWALK") != nullptr)
            return;

        // Mirror the player into the far space: same spot relative to the door, same view direction, just past the
        // far door's plane.
        const osg::Matrix nearToFar = osg::Matrix::inverse(portal.getFarToNear());
        const osg::Vec3f inwardFar = osg::Matrix::transform3x3(portal.getInwardNormal(), nearToFar);
        osg::Vec3f position = playerPos.asVec3() * nearToFar;
        if (side < crossDistance)
            position += inwardFar * (crossDistance - side);

        const float yaw = playerPos.rot[2];
        const osg::Vec3f forward
            = osg::Matrix::transform3x3(osg::Vec3f(std::sin(yaw), std::cos(yaw), 0.f), nearToFar);

        ESM::Position destination;
        destination.pos[0] = position.x();
        destination.pos[1] = position.y();
        destination.pos[2] = position.z();
        destination.rot[0] = playerPos.rot[0];
        destination.rot[1] = 0.f;
        destination.rot[2] = std::atan2(forward.x(), forward.y());

        const ESM::RefId destCell = portal.getDoor().getCellRef().getDestCell();
        Log(Debug::Info) << "DoorPortal: walking through into " << portal.getDestination()->getCell()->getDisplayName()
                         << ": side " << side << " (was " << lastSide << "), player " << playerPos.asVec3() << " yaw "
                         << osg::RadiansToDegrees(yaw) << " -> " << position << " yaw "
                         << osg::RadiansToDegrees(destination.rot[2]) << ", moved on "
                         << std::max(0.f, crossDistance - side);

        mPendingPortalWalk = PendingPortalWalk{ destCell, destination };

        // OPENMW_DOOR_PORTAL_CAPTURE=N saves the next N frames as drawn (like F12) on each walk-through.
        static const int capture = static_cast<int>(getDoorPortalSetting("OPENMW_DOOR_PORTAL_CAPTURE", 0.f));
        sCaptureRequest = capture;
    }

    void Scene::applyPendingPortalWalk()
    {
        if (!mPendingPortalWalk.has_value())
            return;
        const PendingPortalWalk walk = *mPendingPortalWalk;
        mPendingPortalWalk.reset();

        const auto start = std::chrono::steady_clock::now();
        mSeamlessCellChange = true;
        mWorld.changeToCell(walk.mCell, walk.mPosition, true);
        mSeamlessCellChange = false;
        const auto changed = std::chrono::steady_clock::now();

        // The view back through the door, in the frame of arrival: otherwise the doorway shows the wall behind the
        // door for a frame.
        mPortalCooldown = 0.2f;
        mPortalWalkFrames = 4;
        if (std::getenv("OPENMW_DOOR_PORTAL_DEBUG") != nullptr)
        {
            const SceneUtil::PositionAttitudeTransform* base = mWorld.getPlayerPtr().getRefData().getBaseNode();
            Log(Debug::Info) << "DoorPortal debug: just walked: base node "
                             << (base ? base->getPosition() : osg::Vec3f()) << ", parents "
                             << (base ? base->getNumParents() : 0u);
        }
        sDebugWalkFrame = sDebugFrame;
        mPortalLastDoor = Ptr();
        updateDoorPortal(0.f);
        const auto end = std::chrono::steady_clock::now();
        Log(Debug::Info) << "DoorPortal: walked through in "
                         << std::chrono::duration<double, std::milli>(changed - start).count() << " ms, view back in "
                         << std::chrono::duration<double, std::milli>(end - changed).count() << " ms";
    }

    void Scene::unloadCell(CellStore* cell, const DetourNavigator::UpdateGuard* navigatorUpdateGuard)
    {
        if (mActiveCells.find(cell) == mActiveCells.end())
            return;
        Log(Debug::Info) << "Unloading cell " << cell->getCell()->getDescription();

        if (!mPortalLastDoor.isEmpty() && mPortalLastDoor.getCell() == cell)
            mPortalLastDoor = Ptr();
        if (!mPortalHiddenDoor.isEmpty() && mPortalHiddenDoor.getCell() == cell)
            hidePortalDoor(Ptr());

        ListAndResetObjectsVisitor visitor;

        cell->forEach(visitor, true); // Include objects being teleported by Lua
        for (const auto& ptr : visitor.mObjects)
        {
            if (const auto object = mPhysics->getObject(ptr))
            {
                if (object->getShapeInstance()->mVisualCollisionType == Resource::VisualCollisionType::None)
                    mNavigator.removeObject(DetourNavigator::ObjectId(object), navigatorUpdateGuard);
                mPhysics->remove(ptr);
            }
            else if (mPhysics->getActor(ptr))
            {
                mNavigator.removeAgent(mWorld.getPathfindingAgentBounds(ptr));
                mRendering.removeActorPath(ptr);
                mPhysics->remove(ptr);
            }
            else
                ptr.mRef->mData.mPhysicsPostponed = false;
            MWBase::Environment::get().getLuaManager()->objectRemovedFromScene(ptr);
        }

        const auto cellX = cell->getCell()->getGridX();
        const auto cellY = cell->getCell()->getGridY();

        if (cell->getCell()->isExterior())
        {
            mNavigator.removeHeightfield(osg::Vec2i(cellX, cellY), navigatorUpdateGuard);
            mPhysics->removeHeightField(cellX, cellY);
        }

        if (cell->getCell()->hasWater())
            mNavigator.removeWater(osg::Vec2i(cellX, cellY), navigatorUpdateGuard);

        ESM::visit(ESM::VisitOverload{
                       [&](const ESM::Cell& c) {
                           if (const auto pathgrid = mWorld.getStore().get<ESM::Pathgrid>().search(c))
                               mNavigator.removePathgrid(*pathgrid);
                       },
                       [&](const ESM4::Cell& /*c*/) {},
                   },
            *cell->getCell());

        MWBase::Environment::get().getMechanicsManager()->drop(cell);

        mRendering.removeCell(cell);
        MWBase::Environment::get().getWindowManager()->removeCell(cell);

        mWorld.getLocalScripts().clearCell(cell);

        MWBase::Environment::get().getSoundManager()->stopSound(cell);
        mActiveCells.erase(cell);
        // Clean up any effects that may have been spawned while unloading all cells
        if (mActiveCells.empty())
            mRendering.notifyWorldSpaceChanged();
    }

    void Scene::loadCell(CellStore& cell, Loading::Listener* loadingListener, bool respawn, const osg::Vec3f& position,
        const DetourNavigator::UpdateGuard* navigatorUpdateGuard)
    {
        using DetourNavigator::HeightfieldShape;

        assert(mActiveCells.find(&cell) == mActiveCells.end());
        mActiveCells.insert(&cell);

        Log(Debug::Info) << "Loading cell " << cell.getCell()->getDescription();

        const int cellX = cell.getCell()->getGridX();
        const int cellY = cell.getCell()->getGridY();
        const MWWorld::Cell& cellVariant = *cell.getCell();
        ESM::RefId worldspace = cellVariant.getWorldSpace();
        ESM::ExteriorCellLocation cellIndex(cellX, cellY, worldspace);

        if (cellVariant.isExterior())
        {
            std::shared_ptr<const ESMTerrain::LandObject> land = mRendering.getLandManager()->getLand(cellIndex);
            const ESM::LandData* data = land ? land->getData(ESM::Land::DATA_VHGT) : nullptr;
            const int verts = ESM::getLandSize(worldspace);
            const int worldsize = ESM::getCellSize(worldspace);

            if (data)
            {
                mPhysics->addHeightField(data->getHeights().data(), cellX, cellY, worldsize, verts,
                    data->getMinHeight(), data->getMaxHeight(), std::move(land));
            }
            else if (!ESM::isEsm4Ext(worldspace))
            {
                static const std::vector<float> defaultHeight(verts * verts, ESM::Land::DEFAULT_HEIGHT);
                mPhysics->addHeightField(defaultHeight.data(), cellX, cellY, worldsize, verts,
                    ESM::Land::DEFAULT_HEIGHT, ESM::Land::DEFAULT_HEIGHT, std::move(land));
            }
            if (mPhysics->getHeightField(cellX, cellY))
            {
                const osg::Vec2i cellPosition(cellX, cellY);
                const HeightfieldShape shape = [&]() -> HeightfieldShape {
                    if (data == nullptr)
                    {
                        return DetourNavigator::HeightfieldPlane{ static_cast<float>(ESM::Land::DEFAULT_HEIGHT) };
                    }
                    else
                    {
                        DetourNavigator::HeightfieldSurface heights;
                        heights.mHeights = data->getHeights().data();
                        heights.mSize = static_cast<std::size_t>(data->getLandSize());
                        heights.mMinHeight = data->getMinHeight();
                        heights.mMaxHeight = data->getMaxHeight();
                        return heights;
                    }
                }();
                mNavigator.addHeightfield(cellPosition, worldsize, shape, navigatorUpdateGuard);
            }
        }

        ESM::visit(ESM::VisitOverload{
                       [&](const ESM::Cell& c) {
                           if (const auto pathgrid = mWorld.getStore().get<ESM::Pathgrid>().search(c))
                               mNavigator.addPathgrid(c, *pathgrid);
                       },
                       [&](const ESM4::Cell& /*c*/) {},
                   },
            *cell.getCell());

        // register local scripts
        // do this before insertCell, to make sure we don't add scripts from levelled creature spawning twice
        mWorld.getLocalScripts().addCell(&cell);

        if (respawn)
            cell.respawn();

        insertCell(cell, loadingListener, navigatorUpdateGuard);

        mRendering.addCell(&cell);

        MWBase::Environment::get().getWindowManager()->addCell(&cell);
        bool waterEnabled = cellVariant.hasWater() || cell.isExterior();
        float waterLevel = cell.getWaterLevel();
        mRendering.setWaterEnabled(waterEnabled);
        if (waterEnabled)
        {
            mPhysics->enableWater(waterLevel);
            mRendering.setWaterHeight(waterLevel);

            if (cellVariant.isExterior())
            {
                if (mPhysics->getHeightField(cellX, cellY))
                    mNavigator.addWater(
                        osg::Vec2i(cellX, cellY), ESM::Land::REAL_SIZE, waterLevel, navigatorUpdateGuard);
            }
            else
            {
                mNavigator.addWater(
                    osg::Vec2i(cellX, cellY), std::numeric_limits<int>::max(), waterLevel, navigatorUpdateGuard);
            }
        }
        else
            mPhysics->disableWater();

        if (!cell.isExterior() && !cellVariant.isQuasiExterior())
            mRendering.configureAmbient(cellVariant);

        mPreloader->notifyLoaded(&cell);
    }

    void Scene::clear()
    {
        auto navigatorUpdateGuard = mNavigator.makeUpdateGuard();
        for (auto iter = mActiveCells.begin(); iter != mActiveCells.end();)
        {
            auto* cell = *iter++;
            unloadCell(cell, navigatorUpdateGuard.get());
        }
        navigatorUpdateGuard.reset();
        assert(mActiveCells.empty());
        mCurrentCell = nullptr;
        mLowestPoint = std::numeric_limits<float>::max();

        mPreloader->clear();
    }

    osg::Vec4i Scene::gridCenterToBounds(const osg::Vec2i& centerCell) const
    {
        return osg::Vec4i(centerCell.x() - mHalfGridSize, centerCell.y() - mHalfGridSize,
            centerCell.x() + mHalfGridSize + 1, centerCell.y() + mHalfGridSize + 1);
    }

    osg::Vec2i Scene::getNewGridCenter(const osg::Vec3f& pos, const osg::Vec2i* currentGridCenter) const
    {
        ESM::RefId worldspace
            = mCurrentCell ? mCurrentCell->getCell()->getWorldSpace() : ESM::Cell::sDefaultWorldspaceId;
        if (currentGridCenter)
        {
            const osg::Vec2f center = ESM::indexToPosition(
                ESM::ExteriorCellLocation(currentGridCenter->x(), currentGridCenter->y(), worldspace), true);
            float distance = std::max(std::abs(center.x() - pos.x()), std::abs(center.y() - pos.y()));
            int cellSize = ESM::getCellSize(worldspace);
            const float maxDistance = cellSize / 2 + mCellLoadingThreshold; // 1/2 cell size + threshold
            if (distance <= maxDistance)
                return *currentGridCenter;
        }
        ESM::ExteriorCellLocation cellPos = ESM::positionToExteriorCellLocation(pos.x(), pos.y(), worldspace);
        return { cellPos.mX, cellPos.mY };
    }

    void Scene::playerMoved(const osg::Vec3f& pos)
    {
        if (!mCurrentCell)
            return;

        // The player is reset when z is 90 units below the lowest reference bound z.
        constexpr float lowestPointAdjustment = -90.0f;
        if (mCurrentCell->isExterior())
        {
            osg::Vec2i newCell = getNewGridCenter(pos, &mCurrentGridCenter);
            if (newCell != mCurrentGridCenter)
                requestChangeCellGrid(pos, newCell);
        }
        else if (pos.z() < mLowestPoint + lowestPointAdjustment)
        {
            // Player has fallen into the void, reset to interior marker/coc (#1415)
            const std::string_view cellNameId = mCurrentCell->getCell()->getNameId();
            MWBase::World* world = MWBase::Environment::get().getWorld();
            MWWorld::Ptr playerPtr = world->getPlayerPtr();

            // Check that collision is enabled, which is opposite to Vanilla
            // this change was decided in MR #4100 as the behaviour is preferable
            if (world->isActorCollisionEnabled(playerPtr))
            {
                ESM::Position newPos;
                const ESM::RefId refId = world->findInteriorPosition(cellNameId, newPos);

                // Only teleport if that teleport point is > the lowest point, rare edge case
                if (!refId.empty() && newPos.pos[2] >= mLowestPoint - lowestPointAdjustment)
                {
                    MWWorld::ActionTeleport(refId, newPos, false).execute(playerPtr);
                    Log(Debug::Warning) << "Player position has been reset due to falling into the void";
                }
            }
        }
    }

    void Scene::requestChangeCellGrid(const osg::Vec3f& position, const osg::Vec2i& cell, bool changeEvent)
    {
        mChangeCellGridRequest = ChangeCellGridRequest{ position,
            ESM::ExteriorCellLocation(cell.x(), cell.y(), mCurrentCell->getCell()->getWorldSpace()), changeEvent };
    }

    void Scene::changeCellGrid(const osg::Vec3f& pos, ESM::ExteriorCellLocation playerCellIndex, bool changeEvent)
    {
        const int halfGridSize
            = isEsm4Ext(playerCellIndex.mWorldspace) ? Constants::ESM4CellGridRadius : Constants::CellGridRadius;
        auto navigatorUpdateGuard = mNavigator.makeUpdateGuard();
        const int playerCellX = playerCellIndex.mX;
        const int playerCellY = playerCellIndex.mY;

        for (auto iter = mActiveCells.begin(); iter != mActiveCells.end();)
        {
            auto* cell = *iter++;
            if (cell->getCell()->isExterior() && cell->getCell()->getWorldSpace() == playerCellIndex.mWorldspace)
            {
                const auto dx = std::abs(playerCellX - cell->getCell()->getGridX());
                const auto dy = std::abs(playerCellY - cell->getCell()->getGridY());
                if (dx > halfGridSize || dy > halfGridSize)
                    unloadCell(cell, navigatorUpdateGuard.get());
            }
            else
                unloadCell(cell, navigatorUpdateGuard.get());
        }

        const DetourNavigator::CellGridBounds cellGridBounds{
            .mCenter = osg::Vec2i(playerCellX, playerCellY),
            .mHalfSize = halfGridSize,
        };

        mNavigator.updateBounds(playerCellIndex.mWorldspace, cellGridBounds, pos, navigatorUpdateGuard.get());

        mHalfGridSize = halfGridSize;
        mCurrentGridCenter = osg::Vec2i(playerCellX, playerCellY);
        osg::Vec4i newGrid = gridCenterToBounds(mCurrentGridCenter);

        // NOTE: setActiveGrid must be after enableTerrain, otherwise we set the grid in the old exterior worldspace
        mRendering.enableTerrain(true, playerCellIndex.mWorldspace);
        mRendering.setActiveGrid(newGrid);

        mPreloader->setTerrain(mRendering.getTerrain());
        if (mRendering.pagingUnlockCache())
            mPreloader->abortTerrainPreloadExcept(nullptr);
        if (!mPreloader->isTerrainLoaded(PositionCellGrid{ pos, newGrid }, mRendering.getReferenceTime()))
            preloadTerrain(pos, playerCellIndex.mWorldspace, true);
        mPagedRefs.clear();
        mRendering.getPagedRefnums(newGrid, mPagedRefs);

        addPostponedPhysicsObjects();

        std::size_t refsToLoad = 0;
        std::vector<std::pair<int, int>> cellsPositionsToLoad;
        iterateOverCellsAround(playerCellX, playerCellY, mHalfGridSize, [&](int x, int y) {
            const ESM::ExteriorCellLocation location(x, y, playerCellIndex.mWorldspace);
            if (isCellInCollection(location, mActiveCells))
                return;
            refsToLoad += mWorld.getWorldModel().getExterior(location).count();
            cellsPositionsToLoad.emplace_back(x, y);
        });

        // Walking out through a door portal: the street was on screen already.
        Loading::Listener silentListener;
        Loading::Listener* loadingListener = mSeamlessCellChange
            ? &silentListener
            : MWBase::Environment::get().getWindowManager()->getLoadingScreen();
        Loading::ScopedLoad load(loadingListener);
        loadingListener->setLabel("#{OMWEngine:LoadingExterior}");
        loadingListener->setProgressRange(refsToLoad);

        sortCellsToLoad(playerCellX, playerCellY, cellsPositionsToLoad);

        for (const auto& [x, y] : cellsPositionsToLoad)
        {
            ESM::ExteriorCellLocation indexToLoad = { x, y, playerCellIndex.mWorldspace };
            if (!isCellInCollection(indexToLoad, mActiveCells))
            {
                CellStore& cell = mWorld.getWorldModel().getExterior(indexToLoad);
                loadCell(cell, loadingListener, changeEvent, pos, navigatorUpdateGuard.get());
            }
        }

        mNavigator.update(pos, navigatorUpdateGuard.get());

        navigatorUpdateGuard.reset();

        CellStore& current = mWorld.getWorldModel().getExterior(playerCellIndex);
        MWBase::Environment::get().getWindowManager()->changeCell(&current);

        if (changeEvent)
            mCellChanged = true;

        mCellLoaded = true;
    }

    void Scene::addPostponedPhysicsObjects()
    {
        for (const auto& cell : mActiveCells)
        {
            cell->forEach([&](const MWWorld::Ptr& ptr) {
                if (ptr.mRef->mData.mPhysicsPostponed)
                {
                    ptr.mRef->mData.mPhysicsPostponed = false;
                    if (ptr.mRef->mData.isEnabled() && ptr.mRef->mRef.getCount() > 0)
                    {
                        const VFS::Path::Normalized model = getModel(ptr);
                        if (!model.empty())
                        {
                            const auto rotation = makeNodeRotation(ptr, RotationOrder::direct);
                            ptr.getClass().insertObjectPhysics(ptr, model, rotation, *mPhysics);
                        }
                    }
                }
                return true;
            });
        }
    }

    void Scene::testExteriorCells()
    {
        // Note: temporary disable ICO to decrease memory usage
        mRendering.getResourceSystem()->getSceneManager()->setIncrementalCompileOperation(nullptr);

        mRendering.getResourceSystem()->setExpiryDelay(1.f);

        const MWWorld::Store<ESM::Cell>& cells = mWorld.getStore().get<ESM::Cell>();

        Loading::Listener* loadingListener = MWBase::Environment::get().getWindowManager()->getLoadingScreen();
        Loading::ScopedLoad load(loadingListener);
        loadingListener->setProgressRange(cells.getExtSize());

        MWWorld::Store<ESM::Cell>::iterator it = cells.extBegin();
        int i = 1;
        auto navigatorUpdateGuard = mNavigator.makeUpdateGuard();
        for (; it != cells.extEnd(); ++it)
        {
            loadingListener->setLabel("#{OMWEngine:TestingExteriorCells} (" + std::to_string(i) + "/"
                + std::to_string(cells.getExtSize()) + ")...");

            CellStore& cell = mWorld.getWorldModel().getExterior(
                ESM::ExteriorCellLocation(it->mData.mX, it->mData.mY, ESM::Cell::sDefaultWorldspaceId));
            const osg::Vec3f position
                = osg::Vec3f(it->mData.mX + 0.5f, it->mData.mY + 0.5f, 0) * Constants::CellSizeInUnits;
            const osg::Vec2i cellPosition(it->mData.mX, it->mData.mY);

            const DetourNavigator::CellGridBounds cellGridBounds{
                .mCenter = osg::Vec2i(it->mData.mX, it->mData.mY),
                .mHalfSize = Constants::CellGridRadius,
            };

            mNavigator.updateBounds(
                ESM::Cell::sDefaultWorldspaceId, cellGridBounds, position, navigatorUpdateGuard.get());

            loadCell(cell, nullptr, false, position, navigatorUpdateGuard.get());

            mNavigator.update(position, navigatorUpdateGuard.get());
            navigatorUpdateGuard.reset();
            mNavigator.wait(DetourNavigator::WaitConditionType::requiredTilesPresent, nullptr);
            navigatorUpdateGuard = mNavigator.makeUpdateGuard();

            auto iter = mActiveCells.begin();
            while (iter != mActiveCells.end())
            {
                if (it->isExterior() && it->mData.mX == (*iter)->getCell()->getGridX()
                    && it->mData.mY == (*iter)->getCell()->getGridY())
                {
                    unloadCell(*iter, navigatorUpdateGuard.get());
                    break;
                }

                ++iter;
            }

            mRendering.getResourceSystem()->updateCache(mRendering.getReferenceTime());

            loadingListener->increaseProgress(1);
            i++;
        }

        mRendering.getResourceSystem()->getSceneManager()->setIncrementalCompileOperation(
            mRendering.getIncrementalCompileOperation());
        mRendering.getResourceSystem()->setExpiryDelay(Settings::cells().mCacheExpiryDelay);
    }

    void Scene::testInteriorCells()
    {
        // Note: temporary disable ICO to decrease memory usage
        mRendering.getResourceSystem()->getSceneManager()->setIncrementalCompileOperation(nullptr);

        mRendering.getResourceSystem()->setExpiryDelay(1.f);

        const MWWorld::Store<ESM::Cell>& cells = mWorld.getStore().get<ESM::Cell>();

        Loading::Listener* loadingListener = MWBase::Environment::get().getWindowManager()->getLoadingScreen();
        Loading::ScopedLoad load(loadingListener);
        loadingListener->setProgressRange(cells.getIntSize());

        int i = 1;
        MWWorld::Store<ESM::Cell>::iterator it = cells.intBegin();
        auto navigatorUpdateGuard = mNavigator.makeUpdateGuard();
        for (; it != cells.intEnd(); ++it)
        {
            loadingListener->setLabel("#{OMWEngine:TestingInteriorCells} (" + std::to_string(i) + "/"
                + std::to_string(cells.getIntSize()) + ")...");

            CellStore& cell = mWorld.getWorldModel().getInterior(it->mName);
            ESM::Position position;
            mWorld.findInteriorPosition(it->mName, position);
            mNavigator.updateBounds(
                cell.getCell()->getWorldSpace(), std::nullopt, position.asVec3(), navigatorUpdateGuard.get());
            loadCell(cell, nullptr, false, position.asVec3(), navigatorUpdateGuard.get());

            mNavigator.update(position.asVec3(), navigatorUpdateGuard.get());
            navigatorUpdateGuard.reset();
            mNavigator.wait(DetourNavigator::WaitConditionType::requiredTilesPresent, nullptr);
            navigatorUpdateGuard = mNavigator.makeUpdateGuard();

            auto iter = mActiveCells.begin();
            while (iter != mActiveCells.end())
            {
                assert(!(*iter)->getCell()->isExterior());

                if (it->mName == (*iter)->getCell()->getNameId())
                {
                    unloadCell(*iter, navigatorUpdateGuard.get());
                    break;
                }

                ++iter;
            }

            mRendering.getResourceSystem()->updateCache(mRendering.getReferenceTime());

            loadingListener->increaseProgress(1);
            i++;
        }

        mRendering.getResourceSystem()->getSceneManager()->setIncrementalCompileOperation(
            mRendering.getIncrementalCompileOperation());
        mRendering.getResourceSystem()->setExpiryDelay(Settings::cells().mCacheExpiryDelay);
    }

    void Scene::changePlayerCell(CellStore& cell, const ESM::Position& pos, bool adjustPlayerPos)
    {
        mHalfGridSize = cell.getCell()->isEsm4() ? Constants::ESM4CellGridRadius : Constants::CellGridRadius;
        mCurrentCell = &cell;

        mRendering.enableTerrain(cell.isExterior(), cell.getCell()->getWorldSpace());

        MWWorld::Ptr old = mWorld.getPlayerPtr();
        mWorld.getPlayer().setCell(&cell);

        MWWorld::Ptr player = mWorld.getPlayerPtr();
        mRendering.updatePlayerPtr(player);

        // The player is loaded before the scene and by default it is grounded, with the scene fully loaded,
        // we validate and correct this. Only run once, during initial cell load.
        if (old.mCell == &cell)
            mPhysics->traceDown(player, player.getRefData().getPosition().asVec3(), 10.f);

        if (adjustPlayerPos)
        {
            mWorld.moveObject(player, pos.asVec3());
            mWorld.rotateObject(player, pos.asRotationVec3());

            player.getClass().adjustPosition(player, true);
        }

        MWBase::Environment::get().getMechanicsManager()->updateCell(old, player);
        MWBase::Environment::get().getWindowManager()->watchActor(player);

        mPhysics->updatePtr(old, player);

        mWorld.adjustSky();

        mLastPlayerPos = player.getRefData().getPosition().asVec3();
    }

    Scene::Scene(MWWorld::World& world, MWRender::RenderingManager& rendering, MWPhysics::PhysicsSystem* physics,
        DetourNavigator::Navigator& navigator)
        : mCurrentCell(nullptr)
        , mCellChanged(false)
        , mWorld(world)
        , mPhysics(physics)
        , mRendering(rendering)
        , mNavigator(navigator)
        , mCellLoadingThreshold(1024.f)
        , mPreloadDistance(Settings::cells().mPreloadDistance)
        , mPreloadEnabled(Settings::cells().mPreloadEnabled)
        , mPreloadExteriorGrid(Settings::cells().mPreloadExteriorGrid)
        , mPreloadDoors(Settings::cells().mPreloadDoors)
        , mPreloadFastTravel(Settings::cells().mPreloadFastTravel)
        , mPredictionTime(Settings::cells().mPredictionTime)
        , mLowestPoint(std::numeric_limits<float>::max())
    {
        mPreloader = std::make_unique<CellPreloader>(rendering.getResourceSystem(), physics->getShapeManager(),
            rendering.getTerrain(), rendering.getLandManager());
        mPreloader->setWorkQueue(mRendering.getWorkQueue());
        mPreloader->setExpiryDelay(Settings::cells().mPreloadCellExpiryDelay);
        mPreloader->setMinCacheSize(Settings::cells().mPreloadCellCacheMin);
        mPreloader->setMaxCacheSize(Settings::cells().mPreloadCellCacheMax);
        mPreloader->setPreloadInstances(Settings::cells().mPreloadInstances);
    }

    Scene::~Scene()
    {
        for (const std::shared_ptr<SceneUtil::WorkItem>& v : mWorkItems)
            v->abort();

        for (const std::shared_ptr<SceneUtil::WorkItem>& v : mWorkItems)
            v->waitTillDone();
    }

    bool Scene::hasCellChanged() const
    {
        return mCellChanged;
    }

    const Scene::CellStoreCollection& Scene::getActiveCells() const
    {
        return mActiveCells;
    }

    void Scene::changeToInteriorCell(
        std::string_view cellName, const ESM::Position& position, bool adjustPlayerPos, bool changeEvent)
    {
        CellStore& cell = mWorld.getWorldModel().getInterior(cellName);
        bool useFading = (mCurrentCell != nullptr) && !mSeamlessCellChange;
        if (useFading)
            MWBase::Environment::get().getWindowManager()->fadeScreenOut(0.5);

        // Walking through a door portal: the interior was on screen already, do not hide it behind a loading screen.
        Loading::Listener silentListener;
        Loading::Listener* loadingListener = mSeamlessCellChange
            ? &silentListener
            : MWBase::Environment::get().getWindowManager()->getLoadingScreen();
        loadingListener->setLabel("#{OMWEngine:LoadingInterior}");
        Loading::ScopedLoad load(loadingListener);

        if (mCurrentCell == &cell)
        {
            mWorld.moveObject(mWorld.getPlayerPtr(), position.asVec3());
            mWorld.rotateObject(mWorld.getPlayerPtr(), position.asRotationVec3());

            if (adjustPlayerPos)
                mWorld.getPlayerPtr().getClass().adjustPosition(mWorld.getPlayerPtr(), true);
            MWBase::Environment::get().getWindowManager()->fadeScreenIn(0.5);
            return;
        }

        Log(Debug::Info) << "Changing to interior";

        MWBase::Environment::get().getSoundManager()->resetAcousticSpace();

        auto navigatorUpdateGuard = mNavigator.makeUpdateGuard();

        // unload
        for (auto iter = mActiveCells.begin(); iter != mActiveCells.end();)
        {
            auto* cellToUnload = *iter++;
            unloadCell(cellToUnload, navigatorUpdateGuard.get());
        }
        assert(mActiveCells.empty());

        loadingListener->setProgressRange(cell.count());

        mNavigator.updateBounds(
            cell.getCell()->getWorldSpace(), std::nullopt, position.asVec3(), navigatorUpdateGuard.get());

        // Load cell.
        mPagedRefs.clear();
        loadCell(cell, loadingListener, changeEvent, position.asVec3(), navigatorUpdateGuard.get());

        navigatorUpdateGuard.reset();

        changePlayerCell(cell, position, adjustPlayerPos);

        // adjust fog
        mRendering.configureFog(*mCurrentCell->getCell());

        // Sky system
        mWorld.adjustSky();

        if (changeEvent)
            mCellChanged = true;

        mCellLoaded = true;

        if (useFading)
            MWBase::Environment::get().getWindowManager()->fadeScreenIn(0.5);

        MWBase::Environment::get().getWindowManager()->changeCell(mCurrentCell);

        MWBase::Environment::get().getWorld()->getPostProcessor()->setExteriorFlag(cell.getCell()->isQuasiExterior());
    }

    void Scene::changeToExteriorCell(
        const ESM::RefId& extCellId, const ESM::Position& position, bool adjustPlayerPos, bool changeEvent)
    {
        const bool useFading = changeEvent && !mSeamlessCellChange;
        if (useFading)
            MWBase::Environment::get().getWindowManager()->fadeScreenOut(0.5);

        MWBase::Environment::get().getSoundManager()->resetAcousticSpace();

        CellStore& current = mWorld.getWorldModel().getCell(extCellId);

        const osg::Vec2i cellIndex(current.getCell()->getGridX(), current.getCell()->getGridY());

        changeCellGrid(position.asVec3(),
            ESM::ExteriorCellLocation(cellIndex.x(), cellIndex.y(), current.getCell()->getWorldSpace()), changeEvent);

        changePlayerCell(current, position, adjustPlayerPos);

        if (useFading)
            MWBase::Environment::get().getWindowManager()->fadeScreenIn(0.5);

        MWBase::Environment::get().getWorld()->getPostProcessor()->setExteriorFlag(true);
    }

    CellStore* Scene::getCurrentCell()
    {
        return mCurrentCell;
    }

    void Scene::markCellAsUnchanged()
    {
        mCellChanged = false;
    }

    void Scene::insertCell(
        CellStore& cell, Loading::Listener* loadingListener, const DetourNavigator::UpdateGuard* navigatorUpdateGuard)
    {
        const bool isInterior = !cell.isExterior();
        InsertVisitor insertVisitor(cell, loadingListener);
        cell.forEach(insertVisitor);
        insertVisitor.insert(
            [&](const MWWorld::Ptr& ptr) { addObject(ptr, mWorld, mPagedRefs, *mPhysics, mRendering); });
        insertVisitor.insert([&](const MWWorld::Ptr& ptr) {
            addObject(ptr, mWorld, *mPhysics, mLowestPoint, isInterior, mNavigator, navigatorUpdateGuard);
        });
    }

    void Scene::addObjectToScene(const Ptr& ptr)
    {
        const bool isInterior = mCurrentCell && !mCurrentCell->isExterior();
        try
        {
            addObject(ptr, mWorld, mPagedRefs, *mPhysics, mRendering);
            addObject(ptr, mWorld, *mPhysics, mLowestPoint, isInterior, mNavigator);
            mWorld.scaleObject(ptr, ptr.getCellRef().getScale());
        }
        catch (std::exception& e)
        {
            Log(Debug::Error) << "failed to render '" << ptr.getCellRef().getRefId() << "': " << e.what();
        }
    }

    void Scene::removeObjectFromScene(const Ptr& ptr, bool keepActive)
    {
        MWBase::Environment::get().getMechanicsManager()->remove(ptr, keepActive);
        // You'd expect the sounds attached to the object to be stopped here
        // because the object is nowhere to be heard, but in Morrowind, they're not.
        // They're still stopped when the cell is unloaded
        // or if the player moves away far from the object's position.
        // Todd Howard, Who art in Bethesda, hallowed be Thy name.
        MWBase::Environment::get().getLuaManager()->objectRemovedFromScene(ptr);
        if (const auto object = mPhysics->getObject(ptr))
        {
            if (object->getShapeInstance()->mVisualCollisionType == Resource::VisualCollisionType::None)
                mNavigator.removeObject(DetourNavigator::ObjectId(object), nullptr);
        }
        else if (mPhysics->getActor(ptr))
        {
            mNavigator.removeAgent(mWorld.getPathfindingAgentBounds(ptr));
        }
        mPhysics->remove(ptr);
        mRendering.removeObject(ptr);
        if (ptr.getClass().isActor())
            mRendering.removeWaterRippleEmitter(ptr);
        ptr.getRefData().setBaseNode(nullptr);
    }

    bool Scene::isCellActive(const CellStore& cell)
    {
        return mActiveCells.contains(&cell);
    }

    class PreloadMeshItem : public SceneUtil::WorkItem
    {
    public:
        explicit PreloadMeshItem(VFS::Path::NormalizedView mesh, Resource::SceneManager* sceneManager)
            : mMesh(mesh)
            , mSceneManager(sceneManager)
        {
        }

        void doWork() override
        {
            if (mAborted)
                return;

            try
            {
                mSceneManager->getTemplate(mMesh);
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "Failed to get mesh template \"" << mMesh << "\" to preload: " << e.what();
            }
        }

        void abort() override { mAborted = true; }

    private:
        VFS::Path::Normalized mMesh;
        Resource::SceneManager* mSceneManager;
        std::atomic_bool mAborted{ false };
    };

    void Scene::preload(const std::string& mesh, bool useAnim)
    {
        const VFS::Path::Normalized meshPath = useAnim
            ? Misc::ResourceHelpers::correctActorModelPath(
                VFS::Path::toNormalized(mesh), mRendering.getResourceSystem()->getVFS())
            : VFS::Path::toNormalized(mesh);

        if (mRendering.getResourceSystem()->getSceneManager()->checkLoaded(meshPath, mRendering.getReferenceTime()))
            return;

        auto item = std::make_shared<PreloadMeshItem>(meshPath, mRendering.getResourceSystem()->getSceneManager());
        mRendering.getWorkQueue()->addWorkItem(item);
        const auto isDone = [](const std::shared_ptr<SceneUtil::WorkItem>& v) { return v->isDone(); };
        mWorkItems.erase(std::remove_if(mWorkItems.begin(), mWorkItems.end(), isDone), mWorkItems.end());
        mWorkItems.emplace_back(std::move(item));
    }

    void Scene::preloadCells(float dt)
    {
        if (dt <= 1e-06)
            return;
        std::vector<PositionCellGrid> exteriorPositions;

        const MWWorld::ConstPtr player = mWorld.getPlayerPtr();
        osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        osg::Vec3f moved = playerPos - mLastPlayerPos;
        osg::Vec3f predictedPos = playerPos + moved / dt * mPredictionTime;

        if (mCurrentCell->isExterior())
        {
            const MWRender::Camera& camera = *mRendering.getCamera();
            exteriorPositions = terrainPreloadPositions(predictedPos, playerPos, camera.getPosition(),
                camera.getMode() == MWRender::Camera::Mode::Static,
                gridCenterToBounds(getNewGridCenter(predictedPos, nullptr)), mCurrentCell->getCell()->getWorldSpace());
        }

        mLastPlayerPos = playerPos;

        if (mPreloadEnabled)
        {
            if (mPreloadDoors)
                preloadTeleportDoorDestinations(playerPos, predictedPos);
            if (mPreloadExteriorGrid)
                preloadExteriorGrid(playerPos, predictedPos);
            if (mPreloadFastTravel)
                preloadFastTravelDestinations(playerPos, exteriorPositions);
        }

        mPreloader->setTerrainPreloadPositions(exteriorPositions);
    }

    void Scene::preloadTeleportDoorDestinations(const osg::Vec3f& playerPos, const osg::Vec3f& predictedPos)
    {
        std::vector<MWWorld::ConstPtr> teleportDoors;
        for (const MWWorld::CellStore* cellStore : mActiveCells)
        {
            typedef MWWorld::CellRefList<ESM::Door>::List DoorList;
            const DoorList& doors = cellStore->getReadOnlyDoors().mList;
            for (auto& door : doors)
            {
                if (!door.mRef.getTeleport())
                {
                    continue;
                }
                teleportDoors.emplace_back(&door, cellStore);
            }
        }

        for (const MWWorld::ConstPtr& door : teleportDoors)
        {
            float sqrDistToPlayer = (playerPos - door.getRefData().getPosition().asVec3()).length2();
            sqrDistToPlayer
                = std::min(sqrDistToPlayer, (predictedPos - door.getRefData().getPosition().asVec3()).length2());

            if (sqrDistToPlayer < mPreloadDistance * mPreloadDistance)
            {
                CellStore* dest = mWorld.getWorldModel().findCell(door.getCellRef().getDestCell());
                if (dest != nullptr)
                    preloadCellWithSurroundings(*dest);
            }
        }
    }

    void Scene::preloadExteriorGrid(const osg::Vec3f& playerPos, const osg::Vec3f& predictedPos)
    {
        if (!mWorld.isCellExterior())
            return;

        int halfGridSizePlusOne = mHalfGridSize + 1;

        int cellX, cellY;
        cellX = mCurrentGridCenter.x();
        cellY = mCurrentGridCenter.y();
        ESM::RefId extWorldspace = mWorld.getCurrentWorldspace();

        int cellSize = ESM::getCellSize(extWorldspace);

        for (int dx = -halfGridSizePlusOne; dx <= halfGridSizePlusOne; ++dx)
        {
            for (int dy = -halfGridSizePlusOne; dy <= halfGridSizePlusOne; ++dy)
            {
                if (dy != halfGridSizePlusOne && dy != -halfGridSizePlusOne && dx != halfGridSizePlusOne
                    && dx != -halfGridSizePlusOne)
                    continue; // only care about the outer (not yet loaded) part of the grid
                ESM::ExteriorCellLocation cellIndex(cellX + dx, cellY + dy, extWorldspace);
                const osg::Vec2f thisCellCenter = ESM::indexToPosition(cellIndex, true);

                float dist = std::max(
                    std::abs(thisCellCenter.x() - playerPos.x()), std::abs(thisCellCenter.y() - playerPos.y()));
                dist = std::min(dist,
                    std::max(std::abs(thisCellCenter.x() - predictedPos.x()),
                        std::abs(thisCellCenter.y() - predictedPos.y())));
                float loadDist = cellSize / 2 + cellSize - mCellLoadingThreshold + mPreloadDistance;

                if (dist < loadDist)
                    preloadCell(mWorld.getWorldModel().getExterior(cellIndex));
            }
        }
    }

    void Scene::preloadCellWithSurroundings(CellStore& cell)
    {
        if (!cell.isExterior())
        {
            mPreloader->preload(cell, mRendering.getReferenceTime());
            return;
        }

        const int cellX = cell.getCell()->getGridX();
        const int cellY = cell.getCell()->getGridY();

        std::vector<std::pair<int, int>> cells;
        const std::size_t gridSize = static_cast<std::size_t>(2 * mHalfGridSize + 1);
        cells.reserve(gridSize * gridSize);

        iterateOverCellsAround(cellX, cellY, mHalfGridSize, [&](int x, int y) { cells.emplace_back(x, y); });

        sortCellsToLoad(cellX, cellY, cells);

        const std::size_t leftCapacity = mPreloader->getMaxCacheSize() - mPreloader->getCacheSize();
        if (cells.size() > leftCapacity)
        {
            [[maybe_unused]] static const bool logged = [&] {
                Log(Debug::Warning) << "Not enough cell preloader cache capacity to preload exterior cells, consider "
                                       "increasing \"preload cell cache max\" up to "
                                    << (mPreloader->getCacheSize() + cells.size());
                return true;
            }();
            cells.resize(leftCapacity);
        }

        const ESM::RefId worldspace = cell.getCell()->getWorldSpace();
        for (const auto& [x, y] : cells)
            mPreloader->preload(mWorld.getWorldModel().getExterior(ESM::ExteriorCellLocation(x, y, worldspace)),
                mRendering.getReferenceTime());
    }

    void Scene::preloadCell(CellStore& cell)
    {
        mPreloader->preload(cell, mRendering.getReferenceTime());
    }

    void Scene::preloadTerrain(const osg::Vec3f& pos, ESM::RefId worldspace, bool sync)
    {
        if (mRendering.getTerrain()->getWorldspace() != worldspace)
            throw std::runtime_error("preloadTerrain can only work with the current exterior worldspace");

        ESM::ExteriorCellLocation cellPos = ESM::positionToExteriorCellLocation(pos.x(), pos.y(), worldspace);
        // Teleports preload their destination alone.
        const std::vector<PositionCellGrid> positions = terrainPreloadPositions(
            pos, pos, osg::Vec3f(), false, gridCenterToBounds({ cellPos.mX, cellPos.mY }), worldspace);
        mPreloader->abortTerrainPreloadExcept(&positions.front());
        mPreloader->setTerrainPreloadPositions(positions);
        if (!sync)
            return;

        Loading::Listener* loadingListener = MWBase::Environment::get().getWindowManager()->getLoadingScreen();
        Loading::ScopedLoad load(loadingListener);

        loadingListener->setLabel("#{OMWEngine:InitializingData}");

        mPreloader->syncTerrainLoad(*loadingListener);
    }

    void Scene::reloadTerrain()
    {
        mPreloader->setTerrainPreloadPositions({});
    }

    struct ListFastTravelDestinationsVisitor
    {
        ListFastTravelDestinationsVisitor(float preloadDist, const osg::Vec3f& playerPos)
            : mPreloadDist(preloadDist)
            , mPlayerPos(playerPos)
        {
        }

        bool operator()(const MWWorld::Ptr& ptr)
        {
            if ((ptr.getRefData().getPosition().asVec3() - mPlayerPos).length2() > mPreloadDist * mPreloadDist)
                return true;

            if (ptr.getClass().isNpc())
            {
                const std::vector<ESM::Transport::Dest>& transport = ptr.get<ESM::NPC>()->mBase->mTransport.mList;
                mList.insert(mList.begin(), transport.begin(), transport.end());
            }
            else
            {
                const std::vector<ESM::Transport::Dest>& transport = ptr.get<ESM::Creature>()->mBase->mTransport.mList;
                mList.insert(mList.begin(), transport.begin(), transport.end());
            }
            return true;
        }
        float mPreloadDist;
        osg::Vec3f mPlayerPos;
        std::vector<ESM::Transport::Dest> mList;
    };

    void Scene::preloadFastTravelDestinations(
        const osg::Vec3f& playerPos, std::vector<PositionCellGrid>& exteriorPositions)
    {
        ListFastTravelDestinationsVisitor listVisitor(mPreloadDistance, playerPos);
        ESM::RefId extWorldspace = mWorld.getCurrentWorldspace();
        for (MWWorld::CellStore* cellStore : mActiveCells)
        {
            cellStore->forEachType<ESM::NPC>(listVisitor);
            cellStore->forEachType<ESM::Creature>(listVisitor);
        }

        for (ESM::Transport::Dest& dest : listVisitor.mList)
        {
            if (!dest.mCellName.empty())
                preloadCell(mWorld.getWorldModel().getInterior(dest.mCellName));
            else
            {
                osg::Vec3f pos = dest.mPos.asVec3();
                const ESM::ExteriorCellLocation cellIndex
                    = ESM::positionToExteriorCellLocation(pos.x(), pos.y(), extWorldspace);
                preloadCellWithSurroundings(mWorld.getWorldModel().getExterior(cellIndex));
                exteriorPositions.push_back(PositionCellGrid{ pos, gridCenterToBounds(getNewGridCenter(pos)) });
            }
        }
    }

    void Scene::reportStats(unsigned int frameNumber, Misc::FrameStats& stats) const
    {
        mPreloader->reportStats(frameNumber, stats);
    }
}
