#include "doorportal.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <map>
#include <string>
#include <string_view>

#include <osg/ClipNode>
#include <osg/ClipPlane>
#include <osg/ColorMask>
#include <osg/ComputeBoundsVisitor>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/io_utils>
#include <osg/MatrixTransform>
#include <osg/PolygonOffset>
#include <osg/Switch>
#include <osg/Program>
#include <osg/Shader>
#include <osg/Stencil>
#include <osg/TriangleFunctor>
#include <osgUtil/CullVisitor>
#include <osgUtil/IntersectionVisitor>
#include <osgUtil/LineSegmentIntersector>
#include <osgUtil/RenderStage>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loaddoor.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/misc/convert.hpp>
#include <components/misc/resourcehelpers.hpp>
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
#include "../mwmechanics/creaturestats.hpp"

#include "creatureanimation.hpp"
#include "npcanimation.hpp"
#include "../mwworld/livecellref.hpp"

#include "skyutil.hpp"
#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        // Between the opaque world (bin 0) and the opaque depth resolve (RenderBin_OpaqueResolve = 9).
        constexpr int RenderBin_PortalMask = 1;
        constexpr int RenderBin_PortalDepthReset = 2;
        constexpr int RenderBin_PortalFarSpace = 3;
        // Then the far space again, moved towards the camera, where the doorway still shows nothing (makeFillStateSet).
        constexpr int RenderBin_PortalFill = 4; // and 5
        // Last, the doorway's own depth, so that what of the player's space is drawn later (water, transparent meshes,
        // particles) is hidden behind the doorway as behind a pane of glass, not drawn over the far space.
        constexpr int RenderBin_PortalCap = 6;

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

        /// Collects a model's triangles, in the model's own coordinates.
        class TriangleCollector : public osg::NodeVisitor
        {
        public:
            struct Triangle
            {
                osg::Vec3f mCentroid;
                float mArea;
                osg::Vec3f mNormal;
            };

            TriangleCollector()
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
            }

            void apply(osg::Drawable& drawable) override
            {
                struct Functor
                {
                    std::vector<Triangle>* mTriangles = nullptr;
                    osg::Matrix mMatrix;
                    void operator()(const osg::Vec3& a, const osg::Vec3& b, const osg::Vec3& c)
                    {
                        const osg::Vec3f wa = a * mMatrix, wb = b * mMatrix, wc = c * mMatrix;
                        osg::Vec3f normal = (wb - wa) ^ (wc - wa);
                        const float twiceArea = normal.length();
                        if (twiceArea > 0.f)
                            normal /= twiceArea;
                        mTriangles->push_back({ (wa + wb + wc) / 3.f, twiceArea * 0.5f, normal });
                    }
                };
                osg::TriangleFunctor<Functor> functor;
                functor.mTriangles = &mTriangles;
                functor.mMatrix = osg::computeLocalToWorld(getNodePath());
                drawable.accept(functor);
            }

            std::vector<Triangle> mTriangles;
        };

        /// A door model as far as swinging it goes.
        struct DoorShape
        {
            osg::BoundingBox mBounds;
            /// The leaf is wider along x than along y.
            bool mAlongX = true;
            /// The end of the leaf the handle is at: -1 the low end of its wider axis, +1 the high one, 0 unknown.
            int mHandleEnd = 0;
            /// How thick the leaf itself is (its faces, without what sticks out of them).
            float mLeafThickness = 0.f;
            /// Of the leaf's area facing either way across it, the share facing the less common way: about 0.5 for a
            /// leaf with two faces, near 0 for a single plane seen from one side only.
            float mBackShare = 0.f;
        };

        /// Finds the handle as what sticks out of the leaf's faces: the triangles off the slab that holds most of the
        /// leaf's area, if they are a small part of it and sit well to one side.
        int findHandleEnd(const std::vector<TriangleCollector::Triangle>& triangles, bool alongX,
            const osg::BoundingBox& bounds, VFS::Path::NormalizedView model, DoorShape& shape)
        {
            const int w = alongX ? 0 : 1;
            const int t = alongX ? 1 : 0;
            std::vector<TriangleCollector::Triangle> sorted = triangles;
            std::sort(sorted.begin(), sorted.end(),
                [t](const auto& a, const auto& b) { return a.mCentroid[t] < b.mCentroid[t]; });
            float total = 0.f;
            for (const auto& triangle : sorted)
                total += triangle.mArea;
            if (total <= 0.f)
                return 0;
            // The slab: between the tenth and ninetieth area percentiles across the leaf.
            float low = sorted.front().mCentroid[t];
            float high = sorted.back().mCentroid[t];
            float sum = 0.f;
            bool lowFound = false;
            for (const auto& triangle : sorted)
            {
                sum += triangle.mArea;
                if (!lowFound && sum >= 0.1f * total)
                {
                    low = triangle.mCentroid[t];
                    lowFound = true;
                }
                if (sum >= 0.9f * total)
                {
                    high = triangle.mCentroid[t];
                    break;
                }
            }
            const float margin = std::max(1.f, 0.1f * (high - low));
            shape.mLeafThickness = high - low;
            float front = 0.f;
            float back = 0.f;
            for (const auto& triangle : sorted)
            {
                if (triangle.mNormal[t] > 0.5f)
                    front += triangle.mArea;
                else if (triangle.mNormal[t] < -0.5f)
                    back += triangle.mArea;
            }
            shape.mBackShare = front + back > 0.f ? std::min(front, back) / (front + back) : 0.f;
            float outArea = 0.f;
            float outW = 0.f;
            for (const auto& triangle : sorted)
            {
                if (triangle.mCentroid[t] >= low - margin && triangle.mCentroid[t] <= high + margin)
                    continue;
                outArea += triangle.mArea;
                outW += triangle.mCentroid[w] * triangle.mArea;
            }
            const float width = bounds._max[w] - bounds._min[w];
            const float center = 0.5f * (bounds._max[w] + bounds._min[w]);
            int end = 0;
            float where = 0.f;
            if (outArea > 0.f && outArea < 0.3f * total)
            {
                where = outW / outArea;
                if (std::abs(where - center) > 0.15f * width)
                    end = where > center ? 1 : -1;
            }
            Log(Debug::Info) << "DoorPortal: door model " << model.value() << ": " << sorted.size()
                             << " triangles, sticking out " << outArea / total * 100.f << "% of the area, at "
                             << (width > 0.f ? (where - center) / width : 0.f) << " of the width: handle at end " << end;
            return end;
        }

        const DoorShape& getModelShape(Resource::SceneManager& sceneManager, const VFS::Path::Normalized& model)
        {
            static std::map<std::string, DoorShape, std::less<>> cache;
            const auto found = cache.find(model.value());
            if (found != cache.end())
                return found->second;
            DoorShape shape;
            try
            {
                shape.mBounds = getLocalBounds(sceneManager, model);
                if (shape.mBounds.valid())
                {
                    shape.mAlongX = shape.mBounds.xMax() - shape.mBounds.xMin()
                        >= shape.mBounds.yMax() - shape.mBounds.yMin();
                    osg::ref_ptr<const osg::Node> node = sceneManager.getTemplate(model);
                    TriangleCollector collector;
                    // The visitor only reads the node.
                    const_cast<osg::Node*>(node.get())->accept(collector);
                    shape.mHandleEnd = findHandleEnd(collector.mTriangles, shape.mAlongX, shape.mBounds, model, shape);
                }
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "DoorPortal: can't measure door model " << model.value() << ": " << e.what();
            }
            return cache.emplace(std::string(model.value()), shape).first->second;
        }

        int findSwappedHandleEnd(Resource::SceneManager& sceneManager, const VFS::Path::Normalized& original,
            const DoorShape& shape);

        /// The door's own model's shape, with the handle of the model drawn in its place if that is swapped.
        const DoorShape& getDoorShape(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door)
        {
            static std::map<std::string, DoorShape, std::less<>> cache;
            const VFS::Path::Normalized model = door.getClass().getCorrectedModel(door);
            const auto found = cache.find(model.value());
            if (found != cache.end())
                return found->second;
            DoorShape shape = getModelShape(sceneManager, model);
            if (const int swapped = findSwappedHandleEnd(sceneManager, model, shape); swapped != 0)
                shape.mHandleEnd = swapped;
            return cache.emplace(std::string(model.value()), shape).first->second;
        }

        osg::Vec3f makeHinge(const DoorShape& shape, int end)
        {
            osg::Vec3f hinge = shape.mBounds.center();
            if (shape.mAlongX)
                hinge.x() = end < 0 ? shape.mBounds.xMin() : shape.mBounds.xMax();
            else
                hinge.y() = end < 0 ? shape.mBounds.yMin() : shape.mBounds.yMax();
            return hinge;
        }

        /// The point the two doors are glued at: middle of the door's footprint, at floor level, as it stands shut.
        osg::Vec3f getDoorAnchor(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door)
        {
            const osg::BoundingBox bounds = getDoorBounds(sceneManager, door);
            const osg::Vec3f local = bounds.valid() ? osg::Vec3f(bounds.center().x(), bounds.center().y(), bounds.zMin())
                                                    : osg::Vec3f();
            return local * makeObjectMatrix(door.getCellRef().getPosition(), door.getCellRef().getScale());
        }

        /// Where the doorway around a door really is: the middle of the gap in the walls along the door's width, and
        /// the floor in front of it. Doors are often set a little off their doorway, and the two doors of one doorway
        /// differ in how far off, so lining up the doors alone can leave the far room's walls beside the doorway.
        struct Doorway
        {
            float mSideShift = 0.f; ///< along mWidthAxis, from the door's anchor to the middle of the gap
            float mFloor = 0.f; ///< height of the floor in front of the door (the anchor's if none is found)
            osg::Vec3f mWidthAxis;
            osg::Vec3f mNormal; ///< horizontal, from the door into its own room
            bool mFoundSides = false;
            bool mFoundFloor = false;
        };

        float median(std::vector<float> values)
        {
            std::sort(values.begin(), values.end());
            return values[values.size() / 2];
        }

        /// @a front: a horizontal direction from the door into the room the door belongs to.
        Doorway findDoorway(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door,
            const osg::Vec3f& anchor, osg::Vec3f front)
        {
            Doorway result;
            result.mFloor = anchor.z();
            const osg::BoundingBox bounds = getDoorBounds(sceneManager, door);
            if (!bounds.valid())
                return result;
            const osg::Matrix doorMatrix
                = makeObjectMatrix(door.getCellRef().getPosition(), door.getCellRef().getScale());
            const bool alongX = bounds.xMax() - bounds.xMin() >= bounds.yMax() - bounds.yMin();
            osg::Vec3f widthAxis = osg::Matrix::transform3x3(osg::Vec3f(alongX ? 1 : 0, alongX ? 0 : 1, 0), doorMatrix);
            widthAxis.z() = 0.f;
            widthAxis.normalize();
            result.mWidthAxis = widthAxis;
            osg::Vec3f normal(-widthAxis.y(), widthAxis.x(), 0.f);
            front.z() = 0.f;
            if (normal * front < 0.f)
                normal = -normal;
            result.mNormal = normal;
            const float scale = door.getCellRef().getScale();
            const float width = (alongX ? bounds.xMax() - bounds.xMin() : bounds.yMax() - bounds.yMin()) * scale;
            const float height = (bounds.zMax() - bounds.zMin()) * scale;

            // The statics around the door: the walls the doorway is cut into.
            osg::ref_ptr<osg::Group> walls = new osg::Group;
            const float reach = 2.f * width + 256.f;
            door.getCell()->forEachConst([&](const MWWorld::ConstPtr& ptr) {
                if (ptr.getType() != ESM::Static::sRecordId || !ptr.getRefData().isEnabled())
                    return true;
                osg::Vec3f offset = ptr.getRefData().getPosition().asVec3() - anchor;
                offset.z() = 0.f;
                // Big shells have their origin far from the doorway: keep anything whose model is in reach.
                try
                {
                    osg::ref_ptr<const osg::Node> model
                        = sceneManager.getTemplate(ptr.getClass().getCorrectedModel(ptr));
                    const float radius = model->getBound().radius() * ptr.getCellRef().getScale();
                    if (offset.length() > reach + radius)
                        return true;
                    osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform(
                        makeObjectMatrix(ptr.getRefData().getPosition(), ptr.getCellRef().getScale()));
                    transform->addChild(const_cast<osg::Node*>(model.get()));
                    walls->addChild(transform);
                }
                catch (const std::exception&)
                {
                }
                return true;
            });
            if (walls->getNumChildren() == 0)
                return result;

            auto cast = [&](const osg::Vec3f& from, const osg::Vec3f& to) -> std::optional<float> {
                osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector
                    = new osgUtil::LineSegmentIntersector(from, to);
                intersector->setIntersectionLimit(osgUtil::Intersector::LIMIT_NEAREST);
                osgUtil::IntersectionVisitor visitor(intersector);
                walls->accept(visitor);
                if (!intersector->containsIntersections())
                    return std::nullopt;
                return (intersector->getFirstIntersection().getWorldIntersectPoint() - from).length();
            };

            // The sides: rays from the door's middle sideways, at a few heights and depths through the wall.
            std::vector<float> shifts;
            const float maxSide = 1.5f * width;
            for (const float up : { 0.3f, 0.5f, 0.7f })
                for (const float depth : { -12.f, -6.f, 0.f, 6.f, 12.f })
                {
                    const osg::Vec3f from = anchor + osg::Vec3f(0, 0, up * height) + normal * depth;
                    const std::optional<float> right = cast(from, from + widthAxis * maxSide);
                    const std::optional<float> left = cast(from, from - widthAxis * maxSide);
                    // Both sides found, and a gap at least half as wide as the door: not a ray inside a wall.
                    if (right && left && *right + *left > 0.5f * width)
                        shifts.push_back((*right - *left) / 2.f);
                }
            if (shifts.size() >= 3)
            {
                result.mSideShift = median(shifts);
                result.mFoundSides = true;
            }

            // The floor: straight down just in front of the door, on its room's side.
            std::vector<float> floors;
            for (const float ahead : { 24.f, 40.f })
                for (const float side : { -0.25f, 0.f, 0.25f })
                {
                    const osg::Vec3f from = anchor + normal * ahead + widthAxis * (result.mSideShift + side * width)
                        + osg::Vec3f(0, 0, 64.f);
                    if (const std::optional<float> down = cast(from, from - osg::Vec3f(0, 0, 160.f)))
                        floors.push_back(from.z() - *down);
                }
            if (floors.size() >= 2)
            {
                result.mFloor = median(floors);
                result.mFoundFloor = true;
            }
            return result;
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
            // fighting with the door drawn in the scene while that one is still nearly shut. A constant pull only:
            // one by slope pulls it through the door frame when seen along the wall, and the far space shows
            // through a crack between the frame and the wall.
            const float sign = SceneUtil::AutoDepth::isReversed() ? 1.f : -1.f;
            stateSet->setAttributeAndModes(new osg::PolygonOffset(0.f, sign * 4.f), sForced);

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
            // Anywhere in the doorway, and counting what is drawn there: what stays at the reference is still empty.
            osg::ref_ptr<osg::Stencil> stencil = new osg::Stencil;
            stencil->setFunction(osg::Stencil::LEQUAL, sStencilRef, ~0u);
            stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::KEEP, osg::Stencil::INCR);
            stencil->setWriteMask(~0u);
            stateSet->setAttributeAndModes(stencil, sForced);
            return stateSet;
        }

        /// The far space moved towards the camera, drawn only where the doorway still shows nothing. From inside the
        /// wall's thickness, the far room's floor and walls end before the near space's do (the near building is hollow
        /// there): drawn again a little closer, they reach across the gap.
        osg::ref_ptr<osg::StateSet> makeFillStateSet(int order)
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(RenderBin_PortalFill + order, "RenderBin");
            osg::ref_ptr<osg::Stencil> stencil = new osg::Stencil;
            stencil->setFunction(osg::Stencil::EQUAL, sStencilRef, ~0u);
            stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::KEEP, osg::Stencil::INCR);
            stencil->setWriteMask(~0u);
            stateSet->setAttributeAndModes(stencil, sForced);
            return stateSet;
        }

        osg::ref_ptr<osg::StateSet> makeCapStateSet()
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(
                RenderBin_PortalCap, "RenderBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            stateSet->setAttributeAndModes(new osg::ColorMask(false, false, false, false), sForced);
            stateSet->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::ALWAYS, 0.0, 1.0, true), sForced);
            // Wherever the doorway was marked.
            osg::ref_ptr<osg::Stencil> stencil = new osg::Stencil;
            stencil->setFunction(osg::Stencil::LEQUAL, sStencilRef, ~0u);
            stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::KEEP, osg::Stencil::KEEP);
            stencil->setWriteMask(0u);
            stateSet->setAttributeAndModes(stencil, sForced);
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            return stateSet;
        }

        /// Leaves out the lights: copies of the far space's lights would light it twice.
        class NoLightsCallback
            : public SceneUtil::NodeCallback<NoLightsCallback, osg::Node*, osgUtil::CullVisitor*>
        {
        public:
            void operator()(osg::Node* node, osgUtil::CullVisitor* cv)
            {
                const osg::Node::NodeMask mask = cv->getTraversalMask();
                cv->setTraversalMask(mask & ~static_cast<osg::Node::NodeMask>(Mask_Lighting));
                traverse(node, cv);
                cv->setTraversalMask(mask);
            }
        };
    }

    /// Picks how the doorway is masked for the camera drawing it. Seen from in front, the doorway is where the shut
    /// door's mesh would be. Close to it, the camera may stand in the door's thickness (just after walking through,
    /// it stands in the far door's), where that mesh would cover the screen with the far space seen from the wrong
    /// side, or mark nothing: there the doorway is a flat rectangle, larger than it, at its front face (or just in
    /// front of the camera), with the walls and the threshold around it in front. What of the near space lies beyond
    /// it, such as the dark backdrop that buildings keep behind their doors, gives way to the far space. Past that rectangle there is no doorway to see.
    class PortalSideCallback
        : public SceneUtil::NodeCallback<PortalSideCallback, osg::Node*, osgUtil::CullVisitor*>
    {
    public:
        PortalSideCallback(const osg::Vec3f& center, const osg::Vec3f& inward, float outerFace, float innerFace,
            osg::MatrixTransform* quad, std::vector<osg::ref_ptr<osg::Switch>> switches)
            : mCenter(center)
            , mInward(inward)
            , mOuterFace(outerFace)
            , mInnerFace(innerFace)
            , mQuad(quad)
            , mSwitches(std::move(switches))
        {
        }

        void operator()(osg::Node* node, osgUtil::CullVisitor* cv)
        {
            const float side = (cv->getEyeLocal() - mCenter) * mInward;
            static const bool debug = std::getenv("OPENMW_DOOR_PORTAL_DEBUG") != nullptr;
            if (debug && cv->getFrameStamp() != nullptr && cv->getFrameStamp()->getFrameNumber() % 30 == 0)
                Log(Debug::Info) << "DoorPortal debug: eye " << cv->getEyeLocal() << ", side " << side << " (faces "
                                 << mOuterFace << ", " << mInnerFace << ")";
            unsigned int shape = 0; // the door's mesh
            if (side > mInnerFace)
                return; // past the doorway: no doorway to see
            if (side > mOuterFace - 12.f)
            {
                // The doorway's rectangle at the door's front face, or just in front of the camera standing in the
                // door's thickness: whatever of the near space lies beyond it is the far space's.
                shape = 1;
                // OPENMW_DOOR_PORTAL_QUADAHEAD: how far in front of the camera at least (debug).
                static const float ahead = std::getenv("OPENMW_DOOR_PORTAL_QUADAHEAD") != nullptr
                    ? static_cast<float>(std::atof(std::getenv("OPENMW_DOOR_PORTAL_QUADAHEAD")))
                    : 6.f;
                const float plane = std::max(mOuterFace, side + ahead);
                mQuad->setMatrix(osg::Matrix::translate(mInward * plane));
            }
            for (osg::Switch* sw : mSwitches)
                sw->setSingleChildOn(shape);
            traverse(node, cv);
        }

    private:
        osg::Vec3f mCenter;
        osg::Vec3f mInward;
        float mOuterFace;
        float mInnerFace;
        osg::ref_ptr<osg::MatrixTransform> mQuad;
        std::vector<osg::ref_ptr<osg::Switch>> mSwitches;
    };

    namespace
    {
        /// The doorway as a flat rectangle standing upright at @a plane along @a inward from @a center.
        osg::ref_ptr<osg::Node> makeDoorwayQuad(
            const osg::Vec3f& center, const osg::Vec3f& inward, float plane, float halfWidth, float bottom, float top)
        {
            const osg::Vec3f lateral = osg::Vec3f(0, 0, 1) ^ inward;
            const osg::Vec3f base = center + inward * plane;
            osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
            vertices->push_back(base - lateral * halfWidth + osg::Vec3f(0, 0, bottom));
            vertices->push_back(base + lateral * halfWidth + osg::Vec3f(0, 0, bottom));
            vertices->push_back(base + lateral * halfWidth + osg::Vec3f(0, 0, top));
            vertices->push_back(base - lateral * halfWidth + osg::Vec3f(0, 0, top));
            osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
            geometry->setVertexArray(vertices);
            geometry->addPrimitiveSet(new osg::DrawArrays(GL_QUADS, 0, 4));
            geometry->getOrCreateStateSet()->setMode(
                GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED);
            return geometry;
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
            // OPENMW_DOOR_PORTAL_BGDEBUG paints the doorway's background magenta, to tell it from dark meshes.
            static const bool magenta = std::getenv("OPENMW_DOOR_PORTAL_BGDEBUG") != nullptr;
            stateSet->getUniform("portalBackground")
                ->set(magenta ? osg::Vec4f(1.f, 0.f, 1.f, 1.f) : mLook.mBackground);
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

    namespace
    {
        // One-sided load door leaves and the vanilla two-sided doors drawn instead (see doors/DOORS.md).
        // OPENMW_DOOR_PORTAL_SWAPS="original=replacement;..." adds to or overrides these, for trying pairs out.
        std::map<std::string, std::string, std::less<>> makeDoorSwaps()
        {
            std::map<std::string, std::string, std::less<>> swaps{
                { "meshes/d/hlaalu_loaddoor_ 01.nif", "meshes/d/in_hlaalu_door.nif" },
                { "meshes/d/hlaalu_loaddoor_ 02.nif", "meshes/d/in_hlaalu_door.nif" },
                { "meshes/i/in_hlaalu_loaddoor_01.nif", "meshes/d/in_hlaalu_door.nif" },
                { "meshes/i/in_hlaalu_loaddoor_02.nif", "meshes/d/in_hlaalu_door.nif" },
                { "meshes/d/ex_common_door_01.nif", "meshes/d/in_c_door_wood_square.nif" },
                { "meshes/d/in_mh_door_01.nif", "meshes/d/in_mh_door_02.nif" },
                { "meshes/d/ex_mh_door_02.nif", "meshes/d/in_mh_door_02.nif" },
                { "meshes/x/ex_mh_door_01.nif", "meshes/d/in_mh_door_02.nif" },
                { "meshes/d/ex_velothi_loaddoor_01.nif", "meshes/d/in_velothismall_ndoor_01.nif" },
                { "meshes/d/ex_velothi_loaddoor_02.nif", "meshes/d/in_velothismall_ndoor_01.nif" },
                { "meshes/d/ex_imp_loaddoor_01.nif", "meshes/d/in_impsmall_loaddoor_01.nif" },
                { "meshes/d/ex_imp_loaddoor_02.nif", "meshes/d/in_impsmall_loaddoor_01.nif" },
                { "meshes/d/ex_imp_loaddoor_03.nif", "meshes/d/in_impsmall_loaddoor_01.nif" },
                { "meshes/d/ex_cave_door_01.nif", "meshes/d/door_cavern_doors00.nif" },
                { "meshes/d/ex_nord_door_01.nif", "meshes/d/ex_colony_door06.nif" },
                { "meshes/d/ex_nord_door_02.nif", "meshes/d/ex_colony_door06.nif" },
                { "meshes/d/ex_colony_door01.nif", "meshes/d/ex_colony_door06.nif" },
                { "meshes/d/ex_colony_door02.nif", "meshes/d/ex_colony_door06.nif" },
                { "meshes/d/ex_colony_door03.nif", "meshes/d/ex_colony_door06.nif" },
                { "meshes/d/ex_colony_door04.nif", "meshes/d/ex_colony_door06.nif" },
                { "meshes/d/ex_colony_door05.nif", "meshes/d/ex_colony_door06.nif" },
            };
            if (const char* extra = std::getenv("OPENMW_DOOR_PORTAL_SWAPS"))
            {
                std::string_view rest(extra);
                while (!rest.empty())
                {
                    const std::size_t end = std::min(rest.find(';'), rest.size());
                    const std::string_view pair = rest.substr(0, end);
                    const std::size_t equals = pair.find('=');
                    if (equals != std::string_view::npos)
                    {
                        const VFS::Path::Normalized original(pair.substr(0, equals));
                        const VFS::Path::Normalized replacement(pair.substr(equals + 1));
                        if (replacement.value().empty())
                            swaps.erase(std::string(original.value()));
                        else
                            swaps[std::string(original.value())] = replacement.value();
                    }
                    rest.remove_prefix(std::min(end + 1, rest.size()));
                }
            }
            return swaps;
        }
    }

    std::optional<DoorModelSwap> getDoorModelSwap(
        Resource::SceneManager& sceneManager, const VFS::Path::Normalized& original)
    {
        static const bool enabled = [] {
            const char* value = std::getenv("OPENMW_DOOR_PORTAL_SWAP");
            return value == nullptr || std::string_view(value) != "0";
        }();
        if (!enabled)
            return std::nullopt;
        static const std::map<std::string, std::string, std::less<>> swaps = makeDoorSwaps();
        static std::map<std::string, std::optional<DoorModelSwap>, std::less<>> cache;
        const auto cached = cache.find(original.value());
        if (cached != cache.end())
            return cached->second;
        std::optional<DoorModelSwap>& result = cache[std::string(original.value())];
        const auto found = swaps.find(original.value());
        if (found == swaps.end())
            return result;
        const VFS::Path::Normalized replacementPath(found->second);
        const DoorShape& from = getModelShape(sceneManager, original);
        const DoorShape& to = getModelShape(sceneManager, replacementPath);
        if (!from.mBounds.valid() || !to.mBounds.valid())
            return result;

        // Turn the replacement so that its leaf lies along the same axis, stretch it to the original's width and
        // height (keeping its own thickness), and stand it where the original stands.
        osg::Matrix local;
        if (from.mAlongX != to.mAlongX)
            local = osg::Matrix::rotate(static_cast<float>(osg::PI_2), osg::Vec3f(0, 0, 1));
        osg::BoundingBox turned;
        for (unsigned int i = 0; i < 8; ++i)
            turned.expandBy(to.mBounds.corner(i) * local);
        const osg::Vec3f fromSize = from.mBounds._max - from.mBounds._min;
        const osg::Vec3f turnedSize = turned._max - turned._min;
        osg::Vec3f scale(1.f, 1.f, fromSize.z() / turnedSize.z());
        if (from.mAlongX)
            scale.x() = fromSize.x() / turnedSize.x();
        else
            scale.y() = fromSize.y() / turnedSize.y();
        local = local * osg::Matrix::scale(scale);
        osg::BoundingBox fitted;
        for (unsigned int i = 0; i < 8; ++i)
            fitted.expandBy(to.mBounds.corner(i) * local);
        const osg::Vec3f offset(from.mBounds.center().x() - fitted.center().x(),
            from.mBounds.center().y() - fitted.center().y(), from.mBounds.zMin() - fitted.zMin());
        local = local * osg::Matrix::translate(offset);
        result = DoorModelSwap{ replacementPath, local };
        Log(Debug::Info) << "DoorPortal: drawing " << original.value() << " as " << replacementPath.value()
                         << ", stretched " << scale;
        return result;
    }

    namespace
    {
        int findSwappedHandleEnd(Resource::SceneManager& sceneManager, const VFS::Path::Normalized& original,
            const DoorShape& shape)
        {
            const std::optional<DoorModelSwap> swap = getDoorModelSwap(sceneManager, original);
            if (!swap || !shape.mBounds.valid())
                return 0;
            const DoorShape& drawn = getModelShape(sceneManager, swap->mModel);
            if (drawn.mHandleEnd == 0)
                return 0;
            // The drawn model's handle end, carried into the door's own model's coordinates.
            osg::Vec3f handle = drawn.mBounds.center();
            if (drawn.mAlongX)
                handle.x() = drawn.mHandleEnd < 0 ? drawn.mBounds.xMin() : drawn.mBounds.xMax();
            else
                handle.y() = drawn.mHandleEnd < 0 ? drawn.mBounds.yMin() : drawn.mBounds.yMax();
            handle = handle * swap->mLocal;
            const int w = shape.mAlongX ? 0 : 1;
            return handle[w] > shape.mBounds.center()[w] ? 1 : -1;
        }
    }

    void wrapDoorModel(osg::Group& node, const osg::Matrix& local)
    {
        osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform(local);
        transform->setName("Door Model Swap");
        while (node.getNumChildren() > 0)
        {
            transform->addChild(node.getChild(0));
            node.removeChild(0u);
        }
        node.addChild(transform);
    }

    std::string describeDoorModel(Resource::SceneManager& sceneManager, const VFS::Path::Normalized& model)
    {
        const DoorShape& shape = getModelShape(sceneManager, model);
        if (!shape.mBounds.valid())
            return "invalid,,,,";
        const osg::Vec3f size = shape.mBounds._max - shape.mBounds._min;
        const float width = shape.mAlongX ? size.x() : size.y();
        const float thickness = shape.mAlongX ? size.y() : size.x();
        return std::to_string(width) + "," + std::to_string(size.z()) + "," + std::to_string(thickness) + ","
            + std::to_string(shape.mHandleEnd) + "," + (shape.mHandleEnd != 0 ? "found" : "unknown") + ","
            + std::to_string(shape.mLeafThickness) + "," + std::to_string(shape.mBackShare);
    }

    DoorSwing getDoorSwing(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door, const osg::Vec3f& point)
    {
        DoorSwing best;
        const DoorShape& shape = getDoorShape(sceneManager, door);
        if (!shape.mBounds.valid())
            return best;
        const ESM::Position& shut = door.getCellRef().getPosition();
        const osg::Vec3f center = shape.mBounds.center();
        osg::Vec3f towards = point - shut.asVec3();
        towards.z() = 0.f;
        float bestScore = -std::numeric_limits<float>::max();
        for (const float sign : { 1.f, -1.f })
        {
            for (const int end : { -1, 1 })
            {
                // Hinged on the side away from the handle, when the handle was found.
                if (shape.mHandleEnd != 0 && end == shape.mHandleEnd)
                    continue;
                DoorSwing swing;
                swing.mSign = sign;
                swing.mHinge = makeHinge(shape, end);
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
        const DoorShape& shape = getDoorShape(sceneManager, door);
        if (!shape.mBounds.valid())
            return std::nullopt;
        for (const int end : { -1, 1 })
        {
            DoorSwing swing;
            swing.mSign = turned > 0.f ? 1.f : -1.f;
            swing.mHinge = makeHinge(shape, end);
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
        mActors.clear();
        mLookCallback = nullptr;
        mFarDoorNode = nullptr;
        if (mSkyRoot && mSky)
            mSkyRoot->removeChild(mSky);
        mSkyRoot = nullptr;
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

    void DoorPortal::update(float duration)
    {
        for (const std::unique_ptr<Animation>& actor : mActors)
            actor->runAnimation(duration);
    }

    void DoorPortal::showFarDoor(bool show)
    {
        if (mFarDoorNode == nullptr || mFarDoor.isEmpty())
            return;
        mFarDoorNode->setNodeMask(show ? ~0u : 0u);
        if (show)
            mFarDoorNode->setMatrix(
                makeObjectMatrix(mFarDoor.getRefData().getPosition(), mFarDoor.getCellRef().getScale()));
    }

    void DoorPortal::setOpen(bool open)
    {
        mOpen = open;
        if (mRoot)
            mRoot->setNodeMask(open ? Mask_DoorPortal : 0u);
    }

    void DoorPortal::setSky(osg::Group* sky)
    {
        if (mSkyRoot && mSky)
            mSkyRoot->removeChild(mSky);
        mSky = sky;
        if (mSkyRoot && mSky)
            mSkyRoot->addChild(mSky);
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

            // Line up the doorways themselves (the gaps in the walls and the floors in front of them), not just the
            // doors' leaves (OPENMW_DOOR_PORTAL_ALIGN=0 turns this off).
            static const bool align = [] {
                const char* value = std::getenv("OPENMW_DOOR_PORTAL_ALIGN");
                return value == nullptr || std::string_view(value) != "0";
            }();
            osg::Vec3f nearPoint = nearAnchor;
            osg::Vec3f farPoint = farAnchor;
            if (align)
            {
                // Each door's own room is on the side away from where the other door puts the player.
                const Doorway nearWay = findDoorway(
                    sceneManager, door, nearAnchor, farDoor.getCellRef().getDoorDest().asVec3() - nearAnchor);
                const Doorway farWay = findDoorway(
                    sceneManager, farDoor, farAnchor, door.getCellRef().getDoorDest().asVec3() - farAnchor);

                // The leaves' own planes say exactly how the far room has to turn: looking into it through this
                // doorway is looking along the far door's normal. The quarter turns above can't fix a door that
                // stands at an angle to its doorway's walls, or a far room whose arrival spot is off to a side.
                if (nearWay.mNormal.length2() > 0.5f && farWay.mNormal.length2() > 0.5f)
                {
                    osg::Vec3f turned = osg::Matrix::transform3x3(farWay.mNormal, rotation);
                    turned.z() = 0.f;
                    turned.normalize();
                    const osg::Vec3f wanted = -nearWay.mNormal;
                    const float angle = std::atan2(turned.x() * wanted.y() - turned.y() * wanted.x(), turned * wanted);
                    if (std::abs(angle) > osg::DegreesToRadians(1.f))
                    {
                        rotation = rotation * osg::Matrix::rotate(angle, osg::Vec3f(0, 0, 1));
                        Log(Debug::Info) << "DoorPortal: turning the far space by " << osg::RadiansToDegrees(angle)
                                         << " more degrees to line up the door leaves";
                    }
                }
                if (nearWay.mFoundSides && farWay.mFoundSides)
                {
                    nearPoint += nearWay.mWidthAxis * nearWay.mSideShift;
                    farPoint += farWay.mWidthAxis * farWay.mSideShift;
                }
                if (nearWay.mFoundFloor && farWay.mFoundFloor)
                {
                    nearPoint.z() = nearWay.mFloor;
                    farPoint.z() = farWay.mFloor;
                }
                Log(Debug::Info) << "DoorPortal: doorway here " << (nearWay.mFoundSides ? "" : "(no sides) ")
                                 << nearWay.mSideShift << " off the door, floor "
                                 << (nearWay.mFoundFloor ? "" : "(none) ") << nearWay.mFloor - nearAnchor.z()
                                 << "; far " << (farWay.mFoundSides ? "" : "(no sides) ") << farWay.mSideShift
                                 << ", floor " << (farWay.mFoundFloor ? "" : "(none) ")
                                 << farWay.mFloor - farAnchor.z();
            }

            mFarToNear = osg::Matrix::translate(-farPoint) * rotation * osg::Matrix::translate(nearPoint);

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

        // Close to the doorway, the camera can stand in the door's thickness, where its mesh no longer marks the
        // doorway. There the mask is a flat rectangle just behind the door's far face: the walls and the threshold
        // around the doorway stand in front of it and hide what of it is not doorway.
        osg::BoundingBox worldDoor;
        for (unsigned int i = 0; i < 8; ++i)
            worldDoor.expandBy(doorBounds.corner(i) * doorMatrix);
        // Wider and taller than the doorway: from inside the wall's thickness, the near space's walls are hollow there,
        // and the far room's wall around its doorway is what should be seen. Placed along the doorway every frame.
        constexpr float quadMargin = 64.f;
        osg::ref_ptr<osg::MatrixTransform> quad = new osg::MatrixTransform;
        quad->setDataVariance(osg::Object::DYNAMIC);
        quad->addChild(makeDoorwayQuad(mDoorwayCenter, mInwardNormal, 0.f, mDoorwayHalfWidth + quadMargin, -32.f,
            worldDoor.zMax() - mDoorwayCenter.z() + quadMargin));
        osg::ref_ptr<osg::Switch> maskShape = new osg::Switch;
        maskShape->addChild(doorTransform, true);
        maskShape->addChild(quad, false);
        osg::ref_ptr<osg::Switch> resetShape = new osg::Switch;
        resetShape->addChild(doorTransform, true);
        resetShape->addChild(quad, false);
        root->addCullCallback(new PortalSideCallback(mDoorwayCenter, mInwardNormal, mDoorwayOuterFace,
            mDoorwayInnerFace + 1.f, quad, { maskShape, resetShape }));

        osg::ref_ptr<osg::Group> mask = new osg::Group;
        mask->setName("Door Portal Stencil");
        mask->setStateSet(makeMaskStateSet());
        mask->addChild(maskShape);
        root->addChild(mask);

        osg::ref_ptr<osg::Group> depthReset = new osg::Group;
        depthReset->setName("Door Portal Background");
        depthReset->setStateSet(makeDepthResetStateSet());
        depthReset->addCullCallback(mLookCallback);
        depthReset->addChild(resetShape);
        root->addChild(depthReset);

        osg::ref_ptr<osg::Group> cap = new osg::Group;
        cap->setName("Door Portal Cap");
        cap->setStateSet(makeCapStateSet());
        cap->addChild(maskShape);
        root->addChild(cap);

        osg::ref_ptr<osg::MatrixTransform> farSpace = new osg::MatrixTransform(mFarToNear);
        farSpace->setName("Door Portal Far Space");
        farSpace->setStateSet(makeFarSpaceStateSet());
        farSpace->addCullCallback(mLookCallback);
        root->addChild(farSpace);

        // The sky around the camera, turned like the far space (setSky).
        mSkyRoot = new CameraRelativeTransform;
        mSkyRoot->setName("Door Portal Sky");
        farSpace->addChild(mSkyRoot);
        if (mSky)
            mSkyRoot->addChild(mSky);

        int objectCount = 0;
        int lightCount = 0;
        int landCount = 0;
        int actorCount = 0;
        const auto isNearFarDoor = [&](const MWWorld::ConstPtr& ptr) {
            osg::Vec3f offset = ptr.getRefData().getPosition().asVec3() - farAnchor;
            offset.z() = 0.f;
            return offset.length2() <= sExteriorRadius * sExteriorRadius;
        };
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
                if (exterior && !isNearFarDoor(ptr))
                    return true;
                const VFS::Path::Normalized model = cls.getCorrectedModel(ptr);
                if (model.empty())
                    return true;

                osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform(
                    makeObjectMatrix(ptr.getRefData().getPosition(), ptr.getCellRef().getScale()));
                // Lit by the lights around it, including the far space's own lights added below.
                transform->addCullCallback(new SceneUtil::LightListCallback);
                try
                {
                    std::optional<DoorModelSwap> swap;
                    if (ptr.getType() == ESM::Door::sRecordId && ptr.getCellRef().getTeleport())
                        swap = getDoorModelSwap(sceneManager, model);
                    sceneManager.getInstance(swap ? swap->mModel : model, transform);
                    if (swap)
                        wrapDoorModel(*transform, swap->mLocal);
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

            // The actors, standing idle where they are. Their cells are not in the scene, so they have no scene node
            // or animation of their own.
            const auto addActor = [&](const MWWorld::Ptr& ptr) {
                if (!ptr.getRefData().isEnabled() || ptr.getRefData().getBaseNode() != nullptr)
                    return true;
                if (exterior && !isNearFarDoor(ptr))
                    return true;
                const MWWorld::Class& cls = ptr.getClass();
                if (cls.getCreatureStats(ptr).isDead())
                    return true;
                // Actors turn about the vertical only.
                ESM::Position pos = ptr.getRefData().getPosition();
                pos.rot[0] = 0.f;
                pos.rot[1] = 0.f;
                osg::Vec3f scale(1.f, 1.f, 1.f);
                cls.adjustScale(ptr, scale, true);
                scale *= ptr.getCellRef().getScale();
                osg::ref_ptr<osg::MatrixTransform> transform = new osg::MatrixTransform(osg::Matrix::scale(scale)
                    * osg::Matrix::rotate(Misc::Convert::makeOsgQuat(pos)) * osg::Matrix::translate(pos.asVec3()));
                transform->setNodeMask(Mask_Actor);
                transform->addCullCallback(new SceneUtil::LightListCallback);
                try
                {
                    std::unique_ptr<Animation> animation;
                    if (ptr.getType() == ESM::NPC::sRecordId)
                        animation = std::make_unique<NpcAnimation>(ptr, transform, mResourceSystem, true);
                    else
                    {
                        const VFS::Path::Normalized model = cls.getCorrectedModel(ptr);
                        if (model.empty())
                            return true;
                        const VFS::Path::Normalized animationModel
                            = Misc::ResourceHelpers::correctActorModelPath(model, mResourceSystem->getVFS());
                        const bool animated = !(animationModel == model && model.value().ends_with(".nif"));
                        animation = std::make_unique<CreatureAnimation>(
                            ptr, std::string(animationModel.value()), mResourceSystem, animated, transform);
                    }
                    if (animation->hasAnimation("idle"))
                        animation->play("idle", 1, BlendMask::BlendMask_All, false, 1.f, "start", "stop", 0.f,
                            std::numeric_limits<uint32_t>::max(), true);
                    animation->runAnimation(0.f);
                    mActors.push_back(std::move(animation));
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Warning) << "DoorPortal: failed to load " << ptr.getCellRef().getRefId() << ": "
                                        << e.what();
                    return true;
                }
                farSpace->addChild(transform);
                ++actorCount;
                return true;
            };
            cell->forEachType<ESM::NPC>(addActor);
            cell->forEachType<ESM::Creature>(addActor);
        }

        // The far door, drawn where it stands when asked to (showFarDoor).
        mFarDoorNode = new osg::MatrixTransform;
        mFarDoorNode->setNodeMask(0u);
        mFarDoorNode->addCullCallback(new SceneUtil::LightListCallback);
        try
        {
            const VFS::Path::Normalized farModel = farDoor.getClass().getCorrectedModel(farDoor);
            if (const std::optional<DoorModelSwap> swap = getDoorModelSwap(sceneManager, farModel))
            {
                sceneManager.getInstance(swap->mModel, mFarDoorNode);
                wrapDoorModel(*mFarDoorNode, swap->mLocal);
            }
            else
                sceneManager.getInstance(farModel, mFarDoorNode);
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "DoorPortal: failed to load the far door: " << e.what();
        }
        farSpace->addChild(mFarDoorNode);

        // The far space ends at the doorway: what of it lies on this side, such as the dark backdrop that rooms keep
        // behind their doors, would show in front of the doorway. Clipped halfway between the door's middle and its
        // front face, in the far space's coordinates. Not the sky, nor the far door.
        std::vector<osg::ref_ptr<osg::Node>> farObjects;
        for (unsigned int c = 0; c < farSpace->getNumChildren(); ++c)
        {
            osg::Node* child = farSpace->getChild(c);
            if (child != mSkyRoot.get() && child != mFarDoorNode.get())
                farObjects.push_back(child);
        }
        const osg::Matrix nearToFar = osg::Matrix::inverse(mFarToNear);
        const osg::Plane clipPlane(osg::Matrix::transform3x3(mInwardNormal, nearToFar),
            (mDoorwayCenter + mInwardNormal * (mDoorwayOuterFace * 0.5f)) * nearToFar);
        const auto makeClipped = [&](unsigned int planeNumber) {
            osg::ref_ptr<osg::ClipNode> clip = new osg::ClipNode;
            clip->addClipPlane(new osg::ClipPlane(planeNumber, clipPlane));
            // OPENMW_DOOR_PORTAL_NOCLIP leaves the far space unclipped (debug).
            static const bool noClip = std::getenv("OPENMW_DOOR_PORTAL_NOCLIP") != nullptr;
            clip->setLocalStateSetModes(noClip ? osg::StateAttribute::OFF : osg::StateAttribute::ON);
            clip->setCullingActive(false);
            for (const osg::ref_ptr<osg::Node>& object : farObjects)
                clip->addChild(object);
            return clip;
        };
        for (const osg::ref_ptr<osg::Node>& object : farObjects)
            farSpace->removeChild(object);
        // Not plane 0, which the water's reflection uses; one plane each, as the positions of all of them are applied
        // once for the whole frame.
        farSpace->addChild(makeClipped(1));
        // OPENMW_DOOR_PORTAL_NOFAR draws nothing of the far space (debug: with BGDEBUG, shows the mask).
        if (std::getenv("OPENMW_DOOR_PORTAL_NOFAR") != nullptr)
            farSpace->setNodeMask(0u);

        // The fills: the far space again, a little and then more towards the camera. OPENMW_DOOR_PORTAL_NOFILL leaves
        // them out (debug).
        if (std::getenv("OPENMW_DOOR_PORTAL_NOFILL") == nullptr)
        {
            const float shifts[] = { 24.f, 56.f };
            for (unsigned int i = 0; i < 2; ++i)
            {
                osg::ref_ptr<osg::MatrixTransform> fill
                    = new osg::MatrixTransform(mFarToNear * osg::Matrix::translate(-mInwardNormal * shifts[i]));
                fill->setName("Door Portal Fill");
                fill->setStateSet(makeFillStateSet(static_cast<int>(i)));
                fill->addCullCallback(mLookCallback);
                fill->addCullCallback(new NoLightsCallback);
                fill->addChild(makeClipped(2 + i));
                root->addChild(fill);
            }
        }

        mParent->addChild(root);
        mRoot = root;
        mDoor = door;
        mFarDoor = farDoor;
        mDestination = &destination;
        setOpen(false);

        Log(Debug::Info) << "DoorPortal: showing " << destination.getCell()->getDisplayName() << " (" << farCells.size()
                         << " cells, " << objectCount << " objects, " << lightCount << " lights, " << actorCount << " actors, " << landCount
                         << " pieces of land) through door " << door.getCellRef().getRefId() << " at "
                         << door.getRefData().getPosition().asVec3() << ", far door " << farDoor.getCellRef().getRefId()
                         << " at " << farDoor.getCellRef().getPosition().asVec3();
        return true;
    }
}
