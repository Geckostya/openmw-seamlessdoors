#include "doorportal.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <string>

#include <osg/ColorMask>
#include <osg/ComputeBoundsVisitor>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/io_utils>
#include <osg/MatrixTransform>
#include <osg/PolygonOffset>
#include <osg/Program>
#include <osg/Shader>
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

#include "../mwworld/cell.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/livecellref.hpp"

#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        // Between the opaque world (bin 0) and the opaque depth resolve (RenderBin_OpaqueResolve = 9).
        constexpr int RenderBin_PortalMask = 1;
        constexpr int RenderBin_PortalDepthReset = 2;
        constexpr int RenderBin_PortalFarSpace = 3;

        constexpr int sStencilRef = 1;

        // How far from the far door the street is drawn when it is the far space.
        constexpr float sExteriorRadius = 5000.f;

        constexpr osg::StateAttribute::GLModeValue sForced
            = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED;

        osg::Matrix makeObjectMatrix(const ESM::Position& pos, float scale)
        {
            return osg::Matrix::scale(scale, scale, scale) * osg::Matrix::rotate(Misc::Convert::makeOsgQuat(pos))
                * osg::Matrix::translate(pos.asVec3());
        }

        osg::BoundingBox getLocalBounds(Resource::SceneManager& sceneManager, VFS::Path::NormalizedView model)
        {
            // Asked for every door near the player every frame: measure each model once.
            static std::map<std::string, osg::BoundingBox, std::less<>> cache;
            const auto found = cache.find(model.value());
            if (found != cache.end())
                return found->second;
            osg::ref_ptr<const osg::Node> node = sceneManager.getTemplate(model);
            osg::ComputeBoundsVisitor visitor;
            // The visitor only reads the node.
            const_cast<osg::Node*>(node.get())->accept(visitor);
            cache.emplace(std::string(model.value()), visitor.getBoundingBox());
            return visitor.getBoundingBox();
        }

        osg::BoundingBox getDoorBounds(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door)
        {
            return getLocalBounds(sceneManager, door.getClass().getCorrectedModel(door));
        }

        /// The point the two doors are glued at: middle of the door's footprint, at floor level, as it stands shut.
        osg::Vec3f getDoorAnchor(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door)
        {
            const osg::BoundingBox bounds = getDoorBounds(sceneManager, door);
            const osg::Vec3f local = bounds.valid() ? osg::Vec3f(bounds.center().x(), bounds.center().y(), bounds.zMin())
                                                    : osg::Vec3f();
            return local * makeObjectMatrix(door.getCellRef().getPosition(), door.getCellRef().getScale());
        }

        /// A closed box around the door leaf, the mask when the door's mesh can't be loaded.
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
            // The mask is the shut door's mesh: pull it a little towards the camera so that it is not lost to depth
            // fighting with the door drawn in the scene while that one is still nearly shut.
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

        /// Paints the doorway with the far space's background colour (the sky) and pushes its depth to the far plane.
        osg::ref_ptr<osg::Program> makeBackgroundProgram()
        {
            static const char* vertex = "#version 120\n"
                                        "void main() { gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex; }\n";
            static const char* fragment = "#version 120\n"
                                          "uniform vec4 portalBackground;\n"
                                          "void main() { gl_FragData[0] = vec4(portalBackground.rgb, 1.0); }\n";
            osg::ref_ptr<osg::Program> program = new osg::Program;
            program->setName("Door Portal Background");
            program->addShader(new osg::Shader(osg::Shader::VERTEX, vertex));
            program->addShader(new osg::Shader(osg::Shader::FRAGMENT, fragment));
            return program;
        }

        osg::ref_ptr<osg::StateSet> makeDepthResetStateSet()
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(
                RenderBin_PortalDepthReset, "RenderBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            // A zero-width depth range at the far plane writes "infinitely far" for every fragment.
            const double farDepth = SceneUtil::AutoDepth::isReversed() ? 0.0 : 1.0;
            stateSet->setAttributeAndModes(
                new SceneUtil::AutoDepth(osg::Depth::ALWAYS, farDepth, farDepth, true), sForced);
            stateSet->setAttributeAndModes(makeStencilTest(), sForced);
            stateSet->setAttributeAndModes(makeBackgroundProgram(), sForced);
            stateSet->setMode(GL_BLEND, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            // Back faces too: from some angles only the inside of the door frame is visible.
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            return stateSet;
        }

        osg::ref_ptr<osg::StateSet> makeFarSpaceStateSet()
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            // A bin of its own, not forced on the far space's meshes: their transparent bins nest inside it, so they
            // are still drawn after its opaque meshes and sorted by depth.
            stateSet->setRenderBinDetails(RenderBin_PortalFarSpace, "RenderBin");
            stateSet->setAttributeAndModes(makeStencilTest(), sForced);
            return stateSet;
        }
    }

    /// Lights and fogs the far space like it is once the player is in it: its own sun, ambient and fog instead of
    /// those of the player's space. Also gives the doorway its background colour.
    class PortalLookCallback
        : public SceneUtil::NodeCallback<PortalLookCallback, osg::Node*, osgUtil::CullVisitor*>
    {
    public:
        explicit PortalLookCallback(const osg::Matrix& farToNear)
            : mFarToNear(farToNear)
        {
            for (auto& stateSet : mStateSets)
            {
                stateSet = new osg::StateSet;
                stateSet->addUniform(new osg::Uniform("sun.position", osg::Vec4f()));
                stateSet->addUniform(new osg::Uniform("sun.diffuse", osg::Vec4f()));
                stateSet->addUniform(new osg::Uniform("sun.ambient", osg::Vec4f()));
                stateSet->addUniform(new osg::Uniform("sun.specular", osg::Vec4f()));
                stateSet->addUniform(new osg::Uniform("fog.color", osg::Vec4f()));
                stateSet->addUniform(new osg::Uniform("fog.start", 0.f));
                stateSet->addUniform(new osg::Uniform("fog.end", 1.f));
                stateSet->addUniform(new osg::Uniform("portalBackground", osg::Vec4f()));
            }
        }

        void setLook(const DoorPortalLook& look)
        {
            mLook = look;
            mHasLook = true;
        }

        void operator()(osg::Node* node, osgUtil::CullVisitor* cv)
        {
            if (!mHasLook)
            {
                traverse(node, cv);
                return;
            }
            osg::StateSet* stateSet = mStateSets[cv->getTraversalNumber() % 2].get();
            const osg::RefMatrix* viewMatrix = cv->getCurrentRenderStage()->getInitialViewMatrix();
            // Towards the sun: turned with the far space, then into view space as the light manager does.
            stateSet->getUniform("sun.position")->set(mLook.mSunPosition * mFarToNear * (*viewMatrix));
            stateSet->getUniform("sun.diffuse")->set(mLook.mSunDiffuse);
            stateSet->getUniform("sun.ambient")->set(mLook.mAmbient);
            stateSet->getUniform("sun.specular")->set(mLook.mSunSpecular);
            stateSet->getUniform("fog.color")->set(mLook.mFogColor);
            stateSet->getUniform("fog.start")->set(mLook.mFogStart);
            stateSet->getUniform("fog.end")->set(mLook.mFogEnd);
            stateSet->getUniform("portalBackground")->set(mLook.mBackground);
            cv->pushStateSet(stateSet);
            traverse(node, cv);
            cv->popStateSet();
        }

    private:
        osg::Matrix mFarToNear;
        DoorPortalLook mLook;
        bool mHasLook = false;
        osg::ref_ptr<osg::StateSet> mStateSets[2];
    };

    bool isFlatDoor(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door)
    {
        osg::BoundingBox local;
        try
        {
            local = getDoorBounds(sceneManager, door);
        }
        catch (const std::exception&)
        {
            return false;
        }
        if (!local.valid())
            return false;
        // The extent upwards under half the narrower one across, as the door stands in the world.
        const osg::Matrix rotation = osg::Matrix::rotate(Misc::Convert::makeOsgQuat(door.getCellRef().getPosition()));
        osg::BoundingBox world;
        for (unsigned int i = 0; i < 8; ++i)
            world.expandBy(local.corner(i) * rotation);
        const float across = std::min(world.xMax() - world.xMin(), world.yMax() - world.yMin());
        return world.zMax() - world.zMin() < 0.5f * across;
    }

    DoorSwing getDoorSwing(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door, const osg::Vec3f& point)
    {
        DoorSwing best;
        osg::BoundingBox local;
        try
        {
            local = getDoorBounds(sceneManager, door);
        }
        catch (const std::exception&)
        {
            return best;
        }
        if (!local.valid())
            return best;
        const ESM::Position& shut = door.getCellRef().getPosition();
        const osg::Vec3f center = local.center();
        // The hinge sits at one end of the leaf's wider side, in the middle of its thickness.
        const bool alongX = local.xMax() - local.xMin() >= local.yMax() - local.yMin();
        osg::Vec3f towards = point - shut.asVec3();
        towards.z() = 0.f;
        float bestScore = -std::numeric_limits<float>::max();
        for (const float sign : { 1.f, -1.f })
        {
            for (const float end : { -1.f, 1.f })
            {
                DoorSwing swing;
                swing.mSign = sign;
                swing.mHinge = center;
                if (alongX)
                    swing.mHinge.x() = end < 0.f ? local.xMin() : local.xMax();
                else
                    swing.mHinge.y() = end < 0.f ? local.yMin() : local.yMax();
                ESM::Position open = shut;
                open.rot[2] += sign * static_cast<float>(osg::PI_2);
                const osg::Vec3f openPosition = getSwungDoorPosition(door, swing, open.rot[2]);
                for (int i = 0; i < 3; ++i)
                    open.pos[i] = openPosition[i];
                osg::Vec3f leaf = center * makeObjectMatrix(open, door.getCellRef().getScale()) - shut.asVec3();
                leaf.z() = 0.f;
                const float score = leaf * towards;
                if (score > bestScore + 1e-3f)
                {
                    bestScore = score;
                    best = swing;
                }
            }
        }
        return best;
    }

    std::optional<DoorSwing> findDoorSwing(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door)
    {
        const ESM::Position& pos = door.getRefData().getPosition();
        const float turned = pos.rot[2] - door.getCellRef().getPosition().rot[2];
        if (std::abs(turned) < 1e-4f)
            return std::nullopt;
        osg::BoundingBox local;
        try
        {
            local = getDoorBounds(sceneManager, door);
        }
        catch (const std::exception&)
        {
            return std::nullopt;
        }
        if (!local.valid())
            return std::nullopt;
        const bool alongX = local.xMax() - local.xMin() >= local.yMax() - local.yMin();
        for (const float end : { -1.f, 1.f })
        {
            DoorSwing swing;
            swing.mSign = turned > 0.f ? 1.f : -1.f;
            swing.mHinge = local.center();
            if (alongX)
                swing.mHinge.x() = end < 0.f ? local.xMin() : local.xMax();
            else
                swing.mHinge.y() = end < 0.f ? local.yMin() : local.yMax();
            if ((getSwungDoorPosition(door, swing, pos.rot[2]) - pos.asVec3()).length() < 1.f)
                return swing;
        }
        return std::nullopt;
    }

    osg::Vec3f getSwungDoorPosition(const MWWorld::ConstPtr& door, const DoorSwing& swing, float rotZ)
    {
        const ESM::Position& shut = door.getCellRef().getPosition();
        if (rotZ == shut.rot[2])
            return shut.asVec3();
        const float scale = door.getCellRef().getScale();
        const osg::Vec3f hinge = swing.mHinge * makeObjectMatrix(shut, scale);
        ESM::Position turned = shut;
        turned.rot[2] = rotZ;
        for (float& coordinate : turned.pos)
            coordinate = 0.f;
        // The hinge stays where it is; the door's origin goes round it.
        return hinge - swing.mHinge * makeObjectMatrix(turned, scale);
    }

    DoorPortal::DoorPortal(osg::Group* parent, Resource::ResourceSystem* resourceSystem, TerrainFactory terrainFactory)
        : mParent(parent)
        , mResourceSystem(resourceSystem)
        , mTerrainFactory(std::move(terrainFactory))
    {
    }

    DoorPortal::~DoorPortal()
    {
        clear();
    }

    void DoorPortal::set(
        const MWWorld::Ptr& door, MWWorld::CellStore* destination, const std::vector<MWWorld::CellStore*>& farCells)
    {
        if (door.isEmpty() || destination == nullptr)
        {
            clear();
            return;
        }
        if (isActive() && door == mDoor && destination == mDestination)
            return;
        if (farCells.empty())
        {
            clear();
            return;
        }
        if (!mFailedDoor.isEmpty() && door == mFailedDoor)
            return;

        clear();
        if (!build(door, *destination, farCells))
            mFailedDoor = door;
    }

    void DoorPortal::clear()
    {
        if (mRoot)
        {
            mParent->removeChild(mRoot);
            mRoot = nullptr;
        }
        mLookCallback = nullptr;
        mOpen = false;
        mDoor = MWWorld::Ptr();
        mFarDoor = MWWorld::Ptr();
        mDestination = nullptr;
    }

    void DoorPortal::onCellUnloaded(const MWWorld::CellStore* cell)
    {
        if (!mFailedDoor.isEmpty() && mFailedDoor.getCell() == cell)
            mFailedDoor = MWWorld::Ptr();
        if (!mDoor.isEmpty() && mDoor.getCell() == cell)
            clear();
    }

    void DoorPortal::setOpen(bool open)
    {
        mOpen = open;
        if (mRoot)
            mRoot->setNodeMask(open ? Mask_DoorPortal : 0u);
    }

    void DoorPortal::setLook(const DoorPortalLook& look)
    {
        if (mLookCallback)
            mLookCallback->setLook(look);
    }

    bool DoorPortal::build(
        const MWWorld::Ptr& door, MWWorld::CellStore& destination, const std::vector<MWWorld::CellStore*>& farCells)
    {
        Resource::SceneManager& sceneManager = *mResourceSystem->getSceneManager();

        if (door.getRefData().getBaseNode() == nullptr)
            return false;

        // The far space's door in this doorway: the teleport door closest to where this door puts the player.
        const osg::Vec3f arrival = door.getCellRef().getDoorDest().asVec3();
        MWWorld::Ptr farDoor;
        float bestDistance = std::numeric_limits<float>::max();
        for (MWWorld::CellStore* cell : farCells)
        {
            cell->forEachType<ESM::Door>([&](const MWWorld::Ptr& ptr) {
                if (!ptr.getCellRef().getTeleport())
                    return true;
                const float distance = (ptr.getCellRef().getPosition().asVec3() - arrival).length2();
                if (distance < bestDistance)
                {
                    bestDistance = distance;
                    farDoor = ptr;
                }
                return true;
            });
        }
        if (farDoor.isEmpty())
        {
            Log(Debug::Warning) << "DoorPortal: no door back in " << destination.getCell()->getDisplayName();
            return false;
        }

        osg::BoundingBox doorBounds;
        osg::Vec3f farAnchor;
        try
        {
            const osg::Vec3f nearAnchor = getDoorAnchor(sceneManager, door);
            farAnchor = getDoorAnchor(sceneManager, farDoor);
            const osg::Quat nearRotation = Misc::Convert::makeOsgQuat(door.getCellRef().getPosition());
            const osg::Quat farRotation = Misc::Convert::makeOsgQuat(farDoor.getCellRef().getPosition());

            // Far space -> far door's local frame -> turned around -> this door's frame -> the player's space.
            osg::Matrix rotation = osg::Matrix::rotate(farRotation.inverse())
                * osg::Matrix::rotate(osg::PI, osg::Vec3f(0, 0, 1)) * osg::Matrix::rotate(nearRotation);

            // The two doors are often different models whose leaves face different local axes, so the rotations
            // alone can be off by a quarter or half turn. The spots the doors put the player on are in front of
            // each door: turn by the multiple of 90 degrees that makes the far spot lie inwards of this door.
            auto horizontal = [](osg::Vec3f v) {
                v.z() = 0.f;
                v.normalize();
                return v;
            };
            const osg::Vec3f farDir = horizontal(door.getCellRef().getDoorDest().asVec3() - farAnchor);
            const osg::Vec3f nearDir = horizontal(nearAnchor - farDoor.getCellRef().getDoorDest().asVec3());
            if (farDir.length2() > 0.5f && nearDir.length2() > 0.5f)
            {
                int bestTurn = 0;
                float bestDot = -2.f;
                for (int turn = 0; turn < 4; ++turn)
                {
                    const osg::Matrix candidate
                        = rotation * osg::Matrix::rotate(turn * osg::PI_2, osg::Vec3f(0, 0, 1));
                    const float dot = osg::Matrix::transform3x3(farDir, candidate) * nearDir;
                    if (dot > bestDot)
                    {
                        bestDot = dot;
                        bestTurn = turn;
                    }
                }
                if (bestTurn != 0)
                {
                    rotation = rotation * osg::Matrix::rotate(bestTurn * osg::PI_2, osg::Vec3f(0, 0, 1));
                    Log(Debug::Info) << "DoorPortal: turning the far space by " << bestTurn * 90
                                     << " degrees to match the doors' arrival spots";
                }
            }

            mFarToNear = osg::Matrix::translate(-farAnchor) * rotation * osg::Matrix::translate(nearAnchor);

            doorBounds = getDoorBounds(sceneManager, door);
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "DoorPortal: failed to measure doors: " << e.what();
            return false;
        }

        if (!doorBounds.valid())
            return false;

        const osg::Matrix doorMatrix = makeObjectMatrix(door.getCellRef().getPosition(), door.getCellRef().getScale());
        {
            mDoorwayCenter
                = osg::Vec3f(doorBounds.center().x(), doorBounds.center().y(), doorBounds.zMin()) * doorMatrix;
            // The spot the far door puts the player on is in front of this door, on the player's side. Where this
            // door leads to is a worse guide: stairs often turn right behind the door.
            osg::Vec3f inward = mDoorwayCenter - farDoor.getCellRef().getDoorDest().asVec3();
            inward.z() = 0.f;
            if (inward.normalize() == 0.f)
            {
                inward = (door.getCellRef().getDoorDest().asVec3() * mFarToNear) - mDoorwayCenter;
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

        osg::ref_ptr<osg::Group> root = new osg::Group;
        root->setName("Door Portal");
        root->setNodeMask(0u);

        // The doorway is where the shut door's leaf would be seen: its own mesh, placed as it stands shut, is the mask.
        // The leaf swung open stands in front of it and stays drawn. Its bounding box is the fallback.
        osg::ref_ptr<osg::MatrixTransform> doorTransform = new osg::MatrixTransform(doorMatrix);
        try
        {
            sceneManager.getInstance(door.getClass().getCorrectedModel(door), doorTransform);
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "DoorPortal: using the door's box, its mesh failed to load: " << e.what();
            doorTransform->removeChildren(0, doorTransform->getNumChildren());
            osg::BoundingBox box = doorBounds;
            box.xMin() -= 1.f;
            box.yMin() -= 1.f;
            box.xMax() += 1.f;
            box.yMax() += 1.f;
            doorTransform->addChild(makeBox(box));
        }

        mLookCallback = new PortalLookCallback(mFarToNear);

        osg::ref_ptr<osg::Group> mask = new osg::Group;
        mask->setName("Door Portal Stencil");
        mask->setStateSet(makeMaskStateSet());
        mask->addChild(doorTransform);
        root->addChild(mask);

        osg::ref_ptr<osg::Group> depthReset = new osg::Group;
        depthReset->setName("Door Portal Background");
        depthReset->setStateSet(makeDepthResetStateSet());
        depthReset->addCullCallback(mLookCallback);
        depthReset->addChild(doorTransform);
        root->addChild(depthReset);

        osg::ref_ptr<osg::MatrixTransform> farSpace = new osg::MatrixTransform(mFarToNear);
        farSpace->setName("Door Portal Far Space");
        farSpace->setStateSet(makeFarSpaceStateSet());
        farSpace->addCullCallback(mLookCallback);
        root->addChild(farSpace);

        int objectCount = 0;
        int lightCount = 0;
        int landCount = 0;
        for (MWWorld::CellStore* cell : farCells)
        {
            const bool exterior = cell->getCell()->isExterior();
            if (exterior && mTerrainFactory)
            {
                if (osg::ref_ptr<osg::Node> land = mTerrainFactory(
                        cell->getCell()->getWorldSpace(), cell->getCell()->getGridX(), cell->getCell()->getGridY()))
                {
                    farSpace->addChild(land);
                    ++landCount;
                }
            }

            cell->forEachConst([&](const MWWorld::ConstPtr& ptr) {
                if (ptr == farDoor || !ptr.getRefData().isEnabled())
                    return true;
                const MWWorld::Class& cls = ptr.getClass();
                if (cls.isActor())
                    return true;
                if (exterior)
                {
                    osg::Vec3f offset = ptr.getRefData().getPosition().asVec3() - farAnchor;
                    offset.z() = 0.f;
                    if (offset.length2() > sExteriorRadius * sExteriorRadius)
                        return true;
                }
                const VFS::Path::Normalized model = cls.getCorrectedModel(ptr);
                if (model.empty())
                    return true;

                osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform(
                    makeObjectMatrix(ptr.getRefData().getPosition(), ptr.getCellRef().getScale()));
                // Lit by the lights around it, including the far space's own lights added below.
                transform->addCullCallback(new SceneUtil::LightListCallback);
                try
                {
                    sceneManager.getInstance(model, transform);
                    if (ptr.getType() == ESM::Light::sRecordId)
                    {
                        SceneUtil::addLight(transform, SceneUtil::LightCommon(*ptr.get<ESM::Light>()->mBase),
                            Mask_Lighting, exterior);
                        ++lightCount;
                    }
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Warning) << "DoorPortal: failed to load " << model << ": " << e.what();
                    return true;
                }
                farSpace->addChild(transform);
                ++objectCount;
                return true;
            });
        }

        mParent->addChild(root);
        mRoot = root;
        mDoor = door;
        mFarDoor = farDoor;
        mDestination = &destination;
        setOpen(false);

        Log(Debug::Info) << "DoorPortal: showing " << destination.getCell()->getDisplayName() << " (" << farCells.size()
                         << " cells, " << objectCount << " objects, " << lightCount << " lights, " << landCount
                         << " pieces of land) through door " << door.getCellRef().getRefId() << " at "
                         << door.getRefData().getPosition().asVec3() << ", far door " << farDoor.getCellRef().getRefId()
                         << " at " << farDoor.getCellRef().getPosition().asVec3();
        return true;
    }
}
