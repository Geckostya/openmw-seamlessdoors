#include "doorportal.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

#include <osg/ColorMask>
#include <osg/ComputeBoundsVisitor>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/io_utils>
#include <osg/MatrixTransform>
#include <osg/PolygonOffset>
#include <osg/Stencil>
#include <osgUtil/CullVisitor>
#include <osgUtil/RenderStage>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loaddoor.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/misc/convert.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/lightcommon.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/lightutil.hpp>
#include <components/sceneutil/nodecallback.hpp>
#include <components/sceneutil/util.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwworld/cell.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/livecellref.hpp"

#include "renderingmanager.hpp"
#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        // Between the opaque exterior (bin 0) and the opaque depth resolve (RenderBin_OpaqueResolve = 9).
        constexpr int RenderBin_PortalMask = 1;
        constexpr int RenderBin_PortalDepthReset = 2;
        constexpr int RenderBin_PortalInterior = 3;

        constexpr int sStencilRef = 1;

        constexpr osg::StateAttribute::GLModeValue sForced
            = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED;

        osg::Matrix makeObjectMatrix(const ESM::Position& pos, float scale)
        {
            return osg::Matrix::scale(scale, scale, scale) * osg::Matrix::rotate(Misc::Convert::makeOsgQuat(pos))
                * osg::Matrix::translate(pos.asVec3());
        }

        osg::BoundingBox getLocalBounds(Resource::SceneManager& sceneManager, VFS::Path::NormalizedView model)
        {
            osg::ref_ptr<const osg::Node> node = sceneManager.getTemplate(model);
            osg::ComputeBoundsVisitor visitor;
            // The visitor only reads the node.
            const_cast<osg::Node*>(node.get())->accept(visitor);
            return visitor.getBoundingBox();
        }

        /// The point the two doors are glued at: middle of the door's footprint, at floor level.
        osg::Vec3f getDoorAnchor(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door)
        {
            const osg::BoundingBox bounds = getLocalBounds(sceneManager, door.getClass().getCorrectedModel(door));
            const osg::Vec3f local = bounds.valid() ? osg::Vec3f(bounds.center().x(), bounds.center().y(), bounds.zMin())
                                                    : osg::Vec3f();
            const ESM::Position& pos = door.getCellRef().getPosition();
            return local * makeObjectMatrix(pos, door.getCellRef().getScale());
        }

        /// A closed box around the door leaf. Used instead of the door mesh to mark the opening: it has no seams
        /// between the leaf's parts and does not move when the door swings.
        osg::ref_ptr<osg::Geometry> makeBox(const osg::BoundingBox& bounds)
        {
            osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
            for (unsigned int i = 0; i < 8; ++i)
                vertices->push_back(bounds.corner(i));
            // corner(i): bit 0 = x max, bit 1 = y max, bit 2 = z max. Counter-clockwise seen from outside.
            static const GLushort indices[] = {
                0, 2, 3, 0, 3, 1, // z min
                4, 5, 7, 4, 7, 6, // z max
                0, 1, 5, 0, 5, 4, // y min
                2, 6, 7, 2, 7, 3, // y max
                0, 4, 6, 0, 6, 2, // x min
                1, 3, 7, 1, 7, 5, // x max
            };
            osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
            geometry->setVertexArray(vertices);
            geometry->addPrimitiveSet(new osg::DrawElementsUShort(GL_TRIANGLES, std::size(indices), indices));
            geometry->setCullingActive(false);
            return geometry;
        }

        osg::ref_ptr<osg::StateSet> makeMaskStateSet()
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(
                RenderBin_PortalMask, "RenderBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            stateSet->setAttributeAndModes(new osg::ColorMask(false, false, false, false), sForced);
            stateSet->setAttributeAndModes(
                new SceneUtil::AutoDepth(osg::Depth::LEQUAL, 0.0, 1.0, false), sForced);
            // The mask is the door's own mesh, drawn a second time: pull it a little towards the camera so that
            // it is not lost to depth fighting with the door drawn in the scene.
            const float sign = SceneUtil::AutoDepth::isReversed() ? 1.f : -1.f;
            stateSet->setAttributeAndModes(new osg::PolygonOffset(sign * 1.f, sign * 4.f), sForced);

            osg::ref_ptr<osg::Stencil> stencil = new osg::Stencil;
            stencil->setFunction(osg::Stencil::ALWAYS, sStencilRef, ~0u);
            stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::KEEP, osg::Stencil::REPLACE);
            stencil->setWriteMask(~0u);
            stateSet->setAttributeAndModes(stencil, sForced);
            return stateSet;
        }

        osg::ref_ptr<osg::Stencil> makeStencilTest()
        {
            osg::ref_ptr<osg::Stencil> stencil = new osg::Stencil;
            stencil->setFunction(osg::Stencil::EQUAL, sStencilRef, ~0u);
            stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::KEEP, osg::Stencil::KEEP);
            stencil->setWriteMask(0u);
            return stencil;
        }

        osg::ref_ptr<osg::StateSet> makeDepthResetStateSet()
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(
                RenderBin_PortalDepthReset, "RenderBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            stateSet->setAttributeAndModes(new osg::ColorMask(false, false, false, false), sForced);
            // A zero-width depth range at the far plane writes "infinitely far" for every fragment.
            const double farDepth = SceneUtil::AutoDepth::isReversed() ? 0.0 : 1.0;
            stateSet->setAttributeAndModes(
                new SceneUtil::AutoDepth(osg::Depth::ALWAYS, farDepth, farDepth, true), sForced);
            stateSet->setAttributeAndModes(makeStencilTest(), sForced);
            // Back faces too: from some angles only the inside of the door frame is visible.
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            return stateSet;
        }

        /// Lights the interior seen through the portal like the interior itself is lit once the player is inside:
        /// the cell's ambient and directional colours instead of the exterior sun.
        class InteriorSunCallback : public SceneUtil::NodeCallback<InteriorSunCallback, osg::Node*, osgUtil::CullVisitor*>
        {
        public:
            InteriorSunCallback(const MWWorld::Cell& cell, const osg::Matrix& interiorToExterior)
            {
                const osg::Vec4f ambient = getCellAmbientColour(cell);
                const osg::Vec4f diffuse = SceneUtil::colourFromRGB(cell.getMood().mDirectionalColor);
                // The same (nonsensical) direction the engine uses inside, turned with the room.
                const osg::Vec4f interiorSunPos(
                    -1.f, osg::DegreesToRadians(45.f), osg::DegreesToRadians(45.f), 0.f);
                mSunPosition = interiorSunPos * interiorToExterior;
                for (auto& stateSet : mStateSets)
                {
                    stateSet = new osg::StateSet;
                    stateSet->addUniform(new osg::Uniform("sun.position", mSunPosition));
                    stateSet->addUniform(new osg::Uniform("sun.diffuse", diffuse));
                    stateSet->addUniform(new osg::Uniform("sun.ambient", ambient));
                    stateSet->addUniform(new osg::Uniform("sun.specular", diffuse));
                }
            }

            void operator()(osg::Node* node, osgUtil::CullVisitor* cv)
            {
                osg::StateSet* stateSet = mStateSets[cv->getTraversalNumber() % 2].get();
                const osg::RefMatrix* viewMatrix = cv->getCurrentRenderStage()->getInitialViewMatrix();
                stateSet->getUniform("sun.position")->set(mSunPosition * (*viewMatrix));
                cv->pushStateSet(stateSet);
                traverse(node, cv);
                cv->popStateSet();
            }

        private:
            osg::Vec4f mSunPosition;
            osg::ref_ptr<osg::StateSet> mStateSets[2];
        };

        osg::ref_ptr<osg::StateSet> makeInteriorStateSet()
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            // Depth sorted, so the interior's transparent meshes still blend correctly. Opaque meshes are only
            // sorted needlessly, which is acceptable for a handful of rooms.
            stateSet->setRenderBinDetails(
                RenderBin_PortalInterior, "DepthSortedBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            stateSet->setAttributeAndModes(makeStencilTest(), sForced);
            return stateSet;
        }
    }

    DoorPortal::DoorPortal(osg::Group* parent, Resource::ResourceSystem* resourceSystem)
        : mParent(parent)
        , mResourceSystem(resourceSystem)
    {
    }

    DoorPortal::~DoorPortal()
    {
        clear();
    }

    void DoorPortal::set(const MWWorld::Ptr& door, MWWorld::CellStore* interior)
    {
        if (door.isEmpty() || interior == nullptr)
        {
            clear();
            return;
        }
        if (isActive() && door == mDoor && interior == mInterior)
            return;
        if (!mFailedDoor.isEmpty() && door == mFailedDoor)
            return;

        clear();
        if (!build(door, *interior))
            mFailedDoor = door;
    }

    void DoorPortal::clear()
    {
        if (mRoot)
        {
            mParent->removeChild(mRoot);
            mRoot = nullptr;
        }
        mDoor = MWWorld::Ptr();
        mInterior = nullptr;
    }

    void DoorPortal::onCellUnloaded(const MWWorld::CellStore* cell)
    {
        if (!mFailedDoor.isEmpty() && mFailedDoor.getCell() == cell)
            mFailedDoor = MWWorld::Ptr();
        if (mInterior == cell || (!mDoor.isEmpty() && mDoor.getCell() == cell))
            clear();
    }

    bool DoorPortal::build(const MWWorld::Ptr& door, MWWorld::CellStore& interior)
    {
        Resource::SceneManager& sceneManager = *mResourceSystem->getSceneManager();

        if (door.getRefData().getBaseNode() == nullptr)
            return false;

        // The interior's way out: the teleport door closest to where the exterior door puts the player.
        const osg::Vec3f arrival = door.getCellRef().getDoorDest().asVec3();
        MWWorld::ConstPtr exitDoor;
        float bestDistance = std::numeric_limits<float>::max();
        interior.forEachConst([&](const MWWorld::ConstPtr& ptr) {
            if (ptr.getType() != ESM::Door::sRecordId || !ptr.getCellRef().getTeleport())
                return true;
            const float distance = (ptr.getCellRef().getPosition().asVec3() - arrival).length2();
            if (distance < bestDistance)
            {
                bestDistance = distance;
                exitDoor = ptr;
            }
            return true;
        });
        if (exitDoor.isEmpty())
        {
            Log(Debug::Warning) << "DoorPortal: no exit door in " << interior.getCell()->getDisplayName();
            return false;
        }

        osg::BoundingBox doorBounds;
        try
        {
            const osg::Vec3f exteriorAnchor = getDoorAnchor(sceneManager, door);
            const osg::Vec3f interiorAnchor = getDoorAnchor(sceneManager, exitDoor);
            const osg::Quat exteriorRotation = Misc::Convert::makeOsgQuat(door.getCellRef().getPosition());
            const osg::Quat interiorRotation = Misc::Convert::makeOsgQuat(exitDoor.getCellRef().getPosition());

            // Interior -> exit door's local frame -> turned around -> exterior door's frame -> world.
            osg::Matrix rotation = osg::Matrix::rotate(interiorRotation.inverse())
                * osg::Matrix::rotate(osg::PI, osg::Vec3f(0, 0, 1)) * osg::Matrix::rotate(exteriorRotation);

            // The two doors are often different models whose leaves face different local axes, so the rotations
            // alone can be off by a quarter or half turn. The spots the doors put the player on are in front of
            // each door: turn by the multiple of 90 degrees that makes the inside spot lie inwards of the street
            // door.
            auto horizontal = [](osg::Vec3f v) {
                v.z() = 0.f;
                v.normalize();
                return v;
            };
            const osg::Vec3f insideDir = horizontal(door.getCellRef().getDoorDest().asVec3() - interiorAnchor);
            const osg::Vec3f outsideDir = horizontal(exteriorAnchor - exitDoor.getCellRef().getDoorDest().asVec3());
            if (insideDir.length2() > 0.5f && outsideDir.length2() > 0.5f)
            {
                int bestTurn = 0;
                float bestDot = -2.f;
                for (int turn = 0; turn < 4; ++turn)
                {
                    const osg::Matrix candidate
                        = rotation * osg::Matrix::rotate(turn * osg::PI_2, osg::Vec3f(0, 0, 1));
                    const float dot = osg::Matrix::transform3x3(insideDir, candidate) * outsideDir;
                    if (dot > bestDot)
                    {
                        bestDot = dot;
                        bestTurn = turn;
                    }
                }
                if (bestTurn != 0)
                {
                    rotation = rotation * osg::Matrix::rotate(bestTurn * osg::PI_2, osg::Vec3f(0, 0, 1));
                    Log(Debug::Info) << "DoorPortal: turning the interior by " << bestTurn * 90
                                     << " degrees to match the doors' arrival spots";
                }
            }

            mInteriorToExterior
                = osg::Matrix::translate(-interiorAnchor) * rotation * osg::Matrix::translate(exteriorAnchor);

            doorBounds = getLocalBounds(sceneManager, door.getClass().getCorrectedModel(door));
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "DoorPortal: failed to measure doors: " << e.what();
            return false;
        }

        osg::ref_ptr<osg::Group> root = new osg::Group;
        root->setName("Door Portal");
        root->setNodeMask(Mask_DoorPortal);

        if (!doorBounds.valid())
            return false;

        {
            const osg::Matrix doorMatrix
                = makeObjectMatrix(door.getCellRef().getPosition(), door.getCellRef().getScale());
            mDoorwayCenter = osg::Vec3f(doorBounds.center().x(), doorBounds.center().y(), doorBounds.zMin())
                * doorMatrix;
            // The spot the exit door puts the player on is in front of the door, on the street side. Where the
            // door leads to inside is a worse guide: stairs often turn right behind the door.
            osg::Vec3f inward = mDoorwayCenter - exitDoor.getCellRef().getDoorDest().asVec3();
            inward.z() = 0.f;
            if (inward.normalize() == 0.f)
            {
                inward = (door.getCellRef().getDoorDest().asVec3() * mInteriorToExterior) - mDoorwayCenter;
                inward.z() = 0.f;
                if (inward.normalize() == 0.f)
                    return false;
            }
            mInwardNormal = inward;
            const osg::Vec3f lateral = osg::Vec3f(0, 0, 1) ^ mInwardNormal;
            mDoorwayHalfWidth = 0.f;
            mDoorwayOuterFace = 0.f;
            mDoorwayInnerFace = 0.f;
            for (unsigned int i = 0; i < 8; ++i)
            {
                const osg::Vec3f corner = doorBounds.corner(i) * doorMatrix - mDoorwayCenter;
                mDoorwayHalfWidth = std::max(mDoorwayHalfWidth, std::abs(corner * lateral));
                mDoorwayOuterFace = std::min(mDoorwayOuterFace, corner * mInwardNormal);
                mDoorwayInnerFace = std::max(mDoorwayInnerFace, corner * mInwardNormal);
            }
        }
        // The opening is where the door leaf is seen: its own mesh is the mask, so the opening never shows where
        // the leaf is hidden, e.g. by a wall at the building's corner. Its bounding box is the fallback.
        osg::ref_ptr<osg::MatrixTransform> doorTransform = new osg::MatrixTransform(
            makeObjectMatrix(door.getCellRef().getPosition(), door.getCellRef().getScale()));
        try
        {
            sceneManager.getInstance(door.getClass().getCorrectedModel(door), doorTransform);
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "DoorPortal: using the door's box, its mesh failed to load: " << e.what();
            doorTransform->removeChildren(0, doorTransform->getNumChildren());
            doorBounds.xMin() -= 1.f;
            doorBounds.yMin() -= 1.f;
            doorBounds.xMax() += 1.f;
            doorBounds.yMax() += 1.f;
            doorTransform->addChild(makeBox(doorBounds));
        }

        osg::ref_ptr<osg::Group> mask = new osg::Group;
        mask->setName("Door Portal Stencil");
        mask->setStateSet(makeMaskStateSet());
        mask->addChild(doorTransform);
        root->addChild(mask);

        osg::ref_ptr<osg::Group> depthReset = new osg::Group;
        depthReset->setName("Door Portal Depth Reset");
        depthReset->setStateSet(makeDepthResetStateSet());
        depthReset->addChild(doorTransform);
        root->addChild(depthReset);

        osg::ref_ptr<osg::MatrixTransform> room = new osg::MatrixTransform(mInteriorToExterior);
        room->setName("Door Portal Interior");
        room->setStateSet(makeInteriorStateSet());
        // A quasi-exterior (e.g. Ald-ruhn's Manor District) has sky and weather: it is lit like the street.
        if (!interior.getCell()->isQuasiExterior())
            room->addCullCallback(new InteriorSunCallback(*interior.getCell(), mInteriorToExterior));
        root->addChild(room);

        int objectCount = 0;
        int lightCount = 0;
        interior.forEachConst([&](const MWWorld::ConstPtr& ptr) {
            if (ptr == exitDoor || !ptr.getRefData().isEnabled())
                return true;
            const MWWorld::Class& cls = ptr.getClass();
            if (cls.isActor())
                return true;
            const VFS::Path::Normalized model = cls.getCorrectedModel(ptr);
            if (model.empty())
                return true;

            osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform(
                makeObjectMatrix(ptr.getRefData().getPosition(), ptr.getCellRef().getScale()));
            // Lit by the lights around it, including the interior's own lights added below.
            transform->addCullCallback(new SceneUtil::LightListCallback);
            try
            {
                sceneManager.getInstance(model, transform);
                if (ptr.getType() == ESM::Light::sRecordId)
                {
                    SceneUtil::addLight(transform, SceneUtil::LightCommon(*ptr.get<ESM::Light>()->mBase),
                        Mask_Lighting, false);
                    ++lightCount;
                }
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "DoorPortal: failed to load " << model << ": " << e.what();
                return true;
            }
            room->addChild(transform);
            ++objectCount;
            return true;
        });

        mParent->addChild(root);
        mRoot = root;
        mDoor = door;
        mInterior = &interior;

        Log(Debug::Info) << "DoorPortal: showing " << interior.getCell()->getDisplayName() << " (" << objectCount
                         << " objects, " << lightCount << " lights) through door " << door.getCellRef().getRefId() << " at "
                         << door.getRefData().getPosition().asVec3() << ", outside spot "
                         << exitDoor.getCellRef().getDoorDest().asVec3() << " facing "
                         << osg::RadiansToDegrees(exitDoor.getCellRef().getDoorDest().rot[2]);
        return true;
    }
}
