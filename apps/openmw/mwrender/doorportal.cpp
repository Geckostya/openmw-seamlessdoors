#include "doorportal.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <map>
#include <string>
#include <string_view>

#include <osg/BlendColor>
#include <osg/BlendFunc>
#include <osg/ClipNode>
#include <osg/ClipPlane>
#include <osg/ColorMask>
#include <osg/CullFace>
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
        // The doorway is marked in the stencil buffer in three steps (see DoorPortal in the header).
        constexpr int RenderBin_PortalMaskFrame = 1;
        constexpr int RenderBin_PortalMaskNear = 2;
        constexpr int RenderBin_PortalMaskDoor = 3;
        constexpr int RenderBin_PortalMaskOpening = 4;
        constexpr int RenderBin_PortalBackground = 5;
        constexpr int RenderBin_PortalFarSpace = 6;
        constexpr int RenderBin_PortalFarBacks = 7;
        // Last, the doorway's own depth, so that what of the player's space is drawn later (water, transparent meshes,
        // particles) is hidden behind the doorway as behind a pane of glass, not drawn over the far space.
        constexpr int RenderBin_PortalCap = 8;

// The dark in the thickness of a wall, where neither space has anything to show.
#define WALL_COLOUR "0.022, 0.018, 0.014"

        // Stencil values.
        constexpr int sStencilWall = 1; ///< doorway of the player's space where the far space has no opening: wall
        constexpr int sStencilFar = 2; ///< the far space, over its background
        constexpr int sStencilBoth = 3; ///< the player's space as drawn, seen back through the door from past it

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
            /// The leaf's two faces, across it (along y when mAlongX, else along x).
            float mLeafLow = 0.f;
            float mLeafHigh = 0.f;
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
            shape.mLeafLow = low;
            shape.mLeafHigh = high;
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
                    shape.mLeafLow = shape.mLeafHigh = shape.mBounds.center()[shape.mAlongX ? 1 : 0];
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

        /// The statics around a door: the walls its doorway is cut into.
        osg::ref_ptr<osg::Group> collectWalls(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door,
            const osg::Vec3f& anchor, float reach)
        {
            osg::ref_ptr<osg::Group> walls = new osg::Group;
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
            return walls;
        }

        /// Where the surfaces of a doorway's passage (its sides, top and floor) are, by depth into the door's own
        /// space from @a center (on the doorway's plane, at the floor in the middle): rays from the passage's axis
        /// sideways, up and down. For each depth the distances at which they hit, or -1.
        struct PassageProfile
        {
            struct Row
            {
                float mDepth;
                float mLeft, mRight, mUp, mDown;
            };
            std::vector<Row> mRows;
        };

        PassageProfile measurePassage(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door,
            const osg::Vec3f& center, const osg::Vec3f& into, float halfWidth, float height)
        {
            PassageProfile profile;
            osg::ref_ptr<osg::Group> walls = collectWalls(sceneManager, door, center, 4.f * halfWidth + 256.f);
            if (walls->getNumChildren() == 0)
                return profile;
            const osg::Vec3f lateral = osg::Vec3f(0, 0, 1) ^ into;
            const osg::Vec3f up(0, 0, 1);
            auto cast = [&](const osg::Vec3f& from, const osg::Vec3f& direction, float reach) -> float {
                osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector
                    = new osgUtil::LineSegmentIntersector(from, from + direction * reach);
                intersector->setIntersectionLimit(osgUtil::Intersector::LIMIT_NEAREST);
                osgUtil::IntersectionVisitor visitor(intersector);
                walls->accept(visitor);
                if (!intersector->containsIntersections())
                    return -1.f;
                return static_cast<float>((intersector->getFirstIntersection().getWorldIntersectPoint() - from).length());
            };
            for (float depth = -8.f; depth <= 64.f; depth += 2.f)
            {
                const osg::Vec3f axis = center + into * depth + up * (0.5f * height);
                profile.mRows.push_back({ depth, cast(axis, lateral, halfWidth + 32.f),
                    cast(axis, -lateral, halfWidth + 32.f), cast(axis, up, 0.5f * height + 32.f),
                    cast(axis, -up, 0.5f * height + 32.f) });
            }
            return profile;
        }

        /// What stands in a doorway at about its plane: buildings keep a backdrop right behind their doors (dark, or a
        /// piece of wall), a hair to either side of where the leaf's back is reckoned to be. Rays through the
        /// doorway (@a halfWidth wide, @a height high, from @a center on the plane at the floor) from 8 before the
        /// plane to 8 past it along @a along. Where each first hits something, from the plane along @a along.
        std::vector<float> findBackdrop(osg::Group& walls, const osg::Vec3f& center, const osg::Vec3f& along,
            float halfWidth, float height)
        {
            std::vector<float> hits;
            const osg::Vec3f lateral = osg::Vec3f(0, 0, 1) ^ along;
            const std::pair<float, float> spots[] = { { 0.f, 0.5f }, { -0.4f, 0.3f }, { 0.4f, 0.3f }, { -0.4f, 0.7f },
                { 0.4f, 0.7f } };
            for (const auto& [across, up] : spots)
            {
                const osg::Vec3f from
                    = center + lateral * (across * halfWidth) + osg::Vec3f(0, 0, up * height) - along * 8.f;
                osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector
                    = new osgUtil::LineSegmentIntersector(from, from + along * 16.f);
                intersector->setIntersectionLimit(osgUtil::Intersector::LIMIT_NEAREST);
                osgUtil::IntersectionVisitor visitor(intersector);
                walls.accept(visitor);
                if (intersector->containsIntersections())
                    hits.push_back(static_cast<float>(
                                       (intersector->getFirstIntersection().getWorldIntersectPoint() - from).length())
                        - 8.f);
            }
            return hits;
        }

        /// The outline of a doorway's passage where a plane across it cuts the walls, floor and top: rays from
        /// @a axis (a point in the middle of the passage) all round, across @a along. A point for each ray, at
        /// @a reach where it hits nothing (then not found).
        struct Contour
        {
            std::vector<osg::Vec3f> mPoints;
            std::vector<bool> mFound;
            unsigned int mHits = 0;
        };

        /// @a origin: on the cutting plane, in the middle of the doorway at about floor level; @a halfWidth and
        /// @a height: the door's. The floor, the two sides up to half the height and the top are traced apart, so
        /// that the corners at the floor stay corners: first the right side upwards (the first point is the corner),
        /// then the top round from right to left, the left side downwards (the last is the corner), the floor back.
        Contour traceContour(
            osg::Group& walls, const osg::Vec3f& origin, const osg::Vec3f& along, float halfWidth, float height)
        {
            constexpr unsigned int sideCount = 9;
            constexpr unsigned int topCount = 31;
            constexpr unsigned int floorCount = 5;
            const osg::Vec3f up(0, 0, 1);
            const osg::Vec3f lateral = up ^ along;
            const auto cast = [&](const osg::Vec3f& from, const osg::Vec3f& direction, float reach) -> float {
                osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector
                    = new osgUtil::LineSegmentIntersector(from, from + direction * reach);
                intersector->setIntersectionLimit(osgUtil::Intersector::LIMIT_NEAREST);
                osgUtil::IntersectionVisitor visitor(intersector);
                walls.accept(visitor);
                if (!intersector->containsIntersections())
                    return -1.f;
                return static_cast<float>((intersector->getFirstIntersection().getWorldIntersectPoint() - from).length());
            };
            // A ray that slips past the edge of something (a post, a beam) lands far from its neighbours and leaves a
            // tooth in the outline: such a distance becomes the middle one of the five around it.
            const auto smooth = [](std::vector<float>& values, bool round) {
                const std::vector<float> source = values;
                const int count = static_cast<int>(source.size());
                for (int k = 0; k < count; ++k)
                {
                    std::vector<float> around;
                    for (int d = -2; d <= 2; ++d)
                    {
                        const int index = round ? (k + d + count) % count : std::clamp(k + d, 0, count - 1);
                        if (source[index] >= 0.f)
                            around.push_back(source[index]);
                    }
                    if (around.size() < 3)
                        continue;
                    const float middle = median(around);
                    if (source[k] < 0.f || std::abs(source[k] - middle) > 5.f)
                        values[k] = middle;
                }
            };

            Contour contour;
            const float middleHeight = 0.5f * height;
            const float down = cast(origin + up * middleHeight, -up, middleHeight + 48.f);
            const float floor = down >= 0.f ? middleHeight - down : 0.f; // above the origin
            const float reach = halfWidth + 48.f;
            std::vector<float> right, left, top;
            for (unsigned int k = 0; k < sideCount; ++k)
            {
                const float z = floor + 3.f + (middleHeight - 3.f) * static_cast<float>(k) / (sideCount - 1);
                right.push_back(cast(origin + up * z, lateral, reach));
                left.push_back(cast(origin + up * z, -lateral, reach));
            }
            const osg::Vec3f axis = origin + up * (floor + middleHeight);
            const float topReach = std::sqrt(halfWidth * halfWidth + middleHeight * middleHeight) + 48.f;
            for (unsigned int k = 0; k < topCount; ++k)
            {
                const float angle = osg::PIf * static_cast<float>(k + 1) / (topCount + 1);
                top.push_back(cast(axis, lateral * std::cos(angle) + up * std::sin(angle), topReach));
            }
            smooth(right, false);
            smooth(left, false);
            smooth(top, false);
            const auto add = [&](const osg::Vec3f& point, bool found) {
                contour.mPoints.push_back(point);
                contour.mFound.push_back(found);
                if (found)
                    ++contour.mHits;
            };
            const auto sidePoint = [&](unsigned int k, const std::vector<float>& side, float sign) {
                // The lowest point is the corner, on the floor.
                const float z = k == 0 ? floor : floor + 3.f + (middleHeight - 3.f) * static_cast<float>(k) / (sideCount - 1);
                add(origin + up * z + lateral * (sign * (side[k] >= 0.f ? side[k] : halfWidth)), side[k] >= 0.f);
            };
            for (unsigned int k = 0; k < sideCount; ++k)
                sidePoint(k, right, 1.f);
            for (unsigned int k = 0; k < topCount; ++k)
            {
                const float angle = osg::PIf * static_cast<float>(k + 1) / (topCount + 1);
                add(axis + (lateral * std::cos(angle) + up * std::sin(angle)) * (top[k] >= 0.f ? top[k] : topReach),
                    top[k] >= 0.f);
            }
            for (unsigned int k = sideCount; k-- > 0;)
                sidePoint(k, left, -1.f);
            const osg::Vec3f leftCorner = contour.mPoints.back();
            const osg::Vec3f rightCorner = contour.mPoints.front();
            const bool corners = contour.mFound.back() && contour.mFound.front() && down >= 0.f;
            for (unsigned int k = 0; k < floorCount; ++k)
            {
                const float t = static_cast<float>(k + 1) / (floorCount + 1);
                add(leftCorner + (rightCorner - leftCorner) * t, corners);
            }
            return contour;
        }

        /// The lining of the passage between two doorways: a band of faces from outline @a from to outline @a to
        /// (the same number of points, going round the same way), facing the passage's axis. Either its floor
        /// (@a floor) or the rest. Null if there is nothing of that kind.
        osg::ref_ptr<osg::Geometry> makeLining(const Contour& from, const Contour& to, const osg::Vec3f& axis,
            const osg::Vec3f& along, bool floor)
        {
            constexpr float textureSize = 128.f;
            const std::size_t count = from.mPoints.size();
            osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec3Array> normals = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec2Array> uvs = new osg::Vec2Array;
            osg::ref_ptr<osg::Vec4Array> colours = new osg::Vec4Array;
            osg::ref_ptr<osg::Vec4Array> tangents = new osg::Vec4Array;
            osg::ref_ptr<osg::DrawElementsUShort> indices = new osg::DrawElementsUShort(GL_TRIANGLES);
            float around = 0.f;
            for (std::size_t k = 0; k < count; ++k)
            {
                const std::size_t next = (k + 1) % count;
                const osg::Vec3f corners[] = { from.mPoints[k], from.mPoints[next], to.mPoints[next], to.mPoints[k] };
                const float step = (corners[1] - corners[0]).length();
                const float start = around;
                around += step;
                if (!from.mFound[k] || !from.mFound[next] || !to.mFound[k] || !to.mFound[next])
                    continue;
                osg::Vec3f normal = (corners[1] - corners[0]) ^ (corners[3] - corners[0]);
                if (normal.normalize() == 0.f)
                    continue;
                const osg::Vec3f middle = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
                if (normal * (axis - middle) < 0.f)
                    normal = -normal;
                // The floor: what lies flat, under the axis.
                const bool flat = normal.z() > 0.8f && middle.z() < axis.z();
                if (flat != floor)
                    continue;
                osg::Vec3f tangent = corners[1] - corners[0];
                tangent.normalize();
                const GLushort base = static_cast<GLushort>(vertices->size());
                for (unsigned int c = 0; c < 4; ++c)
                {
                    vertices->push_back(corners[c]);
                    normals->push_back(normal);
                    // Models carry the shade of their nooks in their vertex colours; a passage through a wall is one.
                    static const float shade = std::getenv("OPENMW_DOOR_PORTAL_SHADE") != nullptr
                        ? static_cast<float>(std::atof(std::getenv("OPENMW_DOOR_PORTAL_SHADE")))
                        : 0.35f;
                    colours->push_back(osg::Vec4f(shade, shade, shade, 1.f));
                    tangents->push_back(osg::Vec4f(tangent, 1.f));
                    const float u = (c == 0 || c == 3 ? start : start + step) / textureSize;
                    uvs->push_back(osg::Vec2f(u, ((corners[c] - axis) * along) / textureSize));
                }
                for (const GLushort index : { 0, 1, 2, 0, 2, 3 })
                    indices->push_back(base + index);
            }
            if (indices->empty())
                return nullptr;
            osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
            geometry->setVertexArray(vertices);
            geometry->setNormalArray(normals, osg::Array::BIND_PER_VERTEX);
            geometry->setColorArray(colours, osg::Array::BIND_PER_VERTEX);
            for (unsigned int unit = 0; unit < 7; ++unit)
                geometry->setTexCoordArray(unit, uvs, osg::Array::BIND_PER_VERTEX);
            geometry->setTexCoordArray(7, tangents, osg::Array::BIND_PER_VERTEX);
            geometry->addPrimitiveSet(indices);
            geometry->setCullingActive(false);
            return geometry;
        }

        /// @a node under the state sets of @a look, outermost first: drawn as what they were taken from is.
        osg::ref_ptr<osg::Node> wrapLook(osg::ref_ptr<osg::Node> node, const std::vector<osg::ref_ptr<osg::StateSet>>& look)
        {
            for (auto it = look.rbegin(); it != look.rend(); ++it)
            {
                osg::ref_ptr<osg::Group> holder = new osg::Group;
                holder->setStateSet(*it);
                holder->addChild(node);
                node = holder;
            }
            return node;
        }

        /// How what a ray from @a from to @a to first hits of @a walls is drawn: the state sets on the way down to
        /// it, outermost first (its texture, material and shader among them). Empty if nothing is hit, or it has no
        /// texture.
        std::vector<osg::ref_ptr<osg::StateSet>> findWallLook(
            osg::Group& walls, const osg::Vec3f& from, const osg::Vec3f& to)
        {
            std::vector<osg::ref_ptr<osg::StateSet>> look;
            osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector = new osgUtil::LineSegmentIntersector(from, to);
            intersector->setIntersectionLimit(osgUtil::Intersector::LIMIT_NEAREST);
            osgUtil::IntersectionVisitor visitor(intersector);
            walls.accept(visitor);
            if (!intersector->containsIntersections())
                return look;
            const osgUtil::LineSegmentIntersector::Intersection& hit = intersector->getFirstIntersection();
            bool textured = false;
            const auto add = [&](osg::StateSet* stateSet) {
                if (stateSet == nullptr)
                    return;
                look.push_back(stateSet);
                if (stateSet->getTextureAttribute(0, osg::StateAttribute::TEXTURE) != nullptr)
                    textured = true;
            };
            for (osg::Node* node : hit.nodePath)
                if (node != hit.drawable.get())
                    add(node->getStateSet());
            if (hit.drawable != nullptr)
                add(hit.drawable->getStateSet());
            if (!textured)
                look.clear();
            return look;
        }

        /// The end of a wall around a doorway: a face standing in the doorway's plane, facing against @a inward,
        /// textured at the scale walls are, to be drawn with a wall's own state.
        osg::ref_ptr<osg::Geometry> makeWallFace(
            const osg::Vec3f& center, const osg::Vec3f& inward, float plane, float halfWidth, float bottom, float top)
        {
            constexpr float textureSize = 128.f;
            const osg::Vec3f lateral = osg::Vec3f(0, 0, 1) ^ inward;
            const osg::Vec3f base = center + inward * plane;
            osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec3Array> normals = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec2Array> uvs = new osg::Vec2Array;
            osg::ref_ptr<osg::Vec4Array> colours = new osg::Vec4Array;
            osg::ref_ptr<osg::Vec4Array> tangents = new osg::Vec4Array;
            const std::pair<float, float> corners[] = { { -halfWidth, bottom }, { halfWidth, bottom },
                { halfWidth, top }, { -halfWidth, top } };
            for (const auto& [across, up] : corners)
            {
                const osg::Vec3f vertex = base + lateral * across + osg::Vec3f(0, 0, up);
                vertices->push_back(vertex);
                normals->push_back(-inward);
                uvs->push_back(osg::Vec2f((vertex * lateral) / textureSize, vertex.z() / textureSize));
                colours->push_back(osg::Vec4f(1.f, 1.f, 1.f, 1.f));
                tangents->push_back(osg::Vec4f(lateral, 1.f));
            }
            osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
            geometry->setVertexArray(vertices);
            geometry->setNormalArray(normals, osg::Array::BIND_PER_VERTEX);
            geometry->setColorArray(colours, osg::Array::BIND_PER_VERTEX);
            // Every texture stage a wall's shader may read, and the tangents a normal map needs.
            for (unsigned int unit = 0; unit < 7; ++unit)
                geometry->setTexCoordArray(unit, uvs, osg::Array::BIND_PER_VERTEX);
            geometry->setTexCoordArray(7, tangents, osg::Array::BIND_PER_VERTEX);
            static const GLushort indices[] = { 0, 1, 2, 0, 2, 3 };
            geometry->addPrimitiveSet(new osg::DrawElementsUShort(GL_TRIANGLES, 6, indices));
            geometry->setCullingActive(false);
            return geometry;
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

            osg::ref_ptr<osg::Group> walls = collectWalls(sceneManager, door, anchor, 2.f * width + 256.f);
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

        enum class MaskDepth
        {
            Pass, ///< where the shape is in front of what is drawn
            Fail, ///< where it is behind
            Always
        };

        /// Writes @a value to the stencil buffer where the shape is, by @a depth. Draws nothing. The shape is not cut
        /// by the camera's near plane (depth clamp): the doorway can be right in front of the eye.
        osg::ref_ptr<osg::StateSet> makeMaskStateSet(int bin, MaskDepth depth, int value)
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(bin, "RenderBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            stateSet->setAttributeAndModes(new osg::ColorMask(false, false, false, false), sForced);
            stateSet->setAttributeAndModes(
                new SceneUtil::AutoDepth(
                    depth == MaskDepth::Always ? osg::Depth::ALWAYS : osg::Depth::LEQUAL, 0.0, 1.0, false),
                sForced);
            osg::ref_ptr<osg::Stencil> stencil = new osg::Stencil;
            stencil->setFunction(osg::Stencil::ALWAYS, value, ~0u);
            if (depth == MaskDepth::Fail)
                stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::REPLACE, osg::Stencil::KEEP);
            else
                stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::KEEP, osg::Stencil::REPLACE);
            stencil->setWriteMask(~0u);
            stateSet->setAttributeAndModes(stencil, sForced);
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            stateSet->setMode(GL_DEPTH_CLAMP, sForced);
            return stateSet;
        }

        /// Adds one to the stencil where it is @a value and the shape is, whatever is drawn there.
        osg::ref_ptr<osg::StateSet> makeOpeningStateSet(int bin, int value)
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(bin, "RenderBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            stateSet->setAttributeAndModes(new osg::ColorMask(false, false, false, false), sForced);
            stateSet->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::ALWAYS, 0.0, 1.0, false), sForced);
            // Once only, however many of the shape's faces cover the pixel.
            osg::ref_ptr<osg::Stencil> stencil = new osg::Stencil;
            stencil->setFunction(osg::Stencil::EQUAL, value, ~0u);
            stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::KEEP, osg::Stencil::INCR);
            stencil->setWriteMask(~0u);
            stateSet->setAttributeAndModes(stencil, sForced);
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            stateSet->setMode(GL_DEPTH_CLAMP, sForced);
            return stateSet;
        }

        osg::ref_ptr<osg::Stencil> makeStencilTest(osg::Stencil::Function function, int value)
        {
            osg::ref_ptr<osg::Stencil> stencil = new osg::Stencil;
            stencil->setFunction(function, value, ~0u);
            stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::KEEP, osg::Stencil::KEEP);
            stencil->setWriteMask(0u);
            return stencil;
        }

        /// Covers the screen whatever the camera, painted with the far space's background colour (the sky), or
        /// (@a wall) with the dark of a wall's thickness.
        osg::ref_ptr<osg::Geometry> makeScreenQuad(bool wall)
        {
            static const char* vertex = "#version 120\n"
                                        "void main() { gl_Position = vec4(gl_Vertex.xy, 0.0, 1.0); }\n";
            static const char* fragment = "#version 120\n"
                                          "uniform vec4 portalBackground;\n"
                                          "void main() { gl_FragData[0] = vec4(portalBackground.rgb, 1.0); }\n";
            static const char* wallFragment
                = "#version 120\n"
                  "void main() { gl_FragData[0] = vec4(" WALL_COLOUR ", 1.0); }\n";
            osg::ref_ptr<osg::Program> program = new osg::Program;
            program->setName(wall ? "Door Portal Wall" : "Door Portal Background");
            program->addShader(new osg::Shader(osg::Shader::VERTEX, vertex));
            program->addShader(new osg::Shader(osg::Shader::FRAGMENT, wall ? wallFragment : fragment));

            osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
            vertices->push_back(osg::Vec3f(-1, -1, 0));
            vertices->push_back(osg::Vec3f(1, -1, 0));
            vertices->push_back(osg::Vec3f(1, 1, 0));
            vertices->push_back(osg::Vec3f(-1, 1, 0));
            osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
            geometry->setVertexArray(vertices);
            geometry->addPrimitiveSet(new osg::DrawArrays(GL_QUADS, 0, 4));
            geometry->setCullingActive(false);
            geometry->getOrCreateStateSet()->setAttributeAndModes(program, sForced);
            geometry->getOrCreateStateSet()->setMode(
                GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED);
            return geometry;
        }

        /// Where the stencil is @a value: depth pushed to the far plane, and the colour of the shape drawn.
        osg::ref_ptr<osg::StateSet> makeBackgroundStateSet(int value)
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(
                RenderBin_PortalBackground, "RenderBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            // A zero-width depth range at the far plane writes "infinitely far" for every fragment.
            const double farDepth = SceneUtil::AutoDepth::isReversed() ? 0.0 : 1.0;
            stateSet->setAttributeAndModes(
                new SceneUtil::AutoDepth(osg::Depth::ALWAYS, farDepth, farDepth, true), sForced);
            stateSet->setAttributeAndModes(makeStencilTest(osg::Stencil::EQUAL, value), sForced);
            stateSet->setMode(GL_BLEND, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            return stateSet;
        }

        osg::ref_ptr<osg::StateSet> makeFarSpaceStateSet()
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            // A bin of its own, not forced on the far space's meshes: their transparent bins nest inside it, so they
            // are still drawn after its opaque meshes and sorted by depth.
            stateSet->setRenderBinDetails(RenderBin_PortalFarSpace, "RenderBin");
            stateSet->setAttributeAndModes(makeStencilTest(osg::Stencil::EQUAL, sStencilFar), sForced);
            return stateSet;
        }

        /// The doorway's depth where the far space shows: of the shape drawn, or (@a nearest) of the near plane, which
        /// hides everything the player's space draws later.
        osg::ref_ptr<osg::StateSet> makeCapStateSet(bool nearest)
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(
                RenderBin_PortalCap, "RenderBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            stateSet->setAttributeAndModes(new osg::ColorMask(false, false, false, false), sForced);
            const double nearDepth = SceneUtil::AutoDepth::isReversed() ? 1.0 : 0.0;
            stateSet->setAttributeAndModes(nearest
                    ? new SceneUtil::AutoDepth(osg::Depth::ALWAYS, nearDepth, nearDepth, true)
                    : new SceneUtil::AutoDepth(osg::Depth::ALWAYS, 0.0, 1.0, true),
                sForced);
            stateSet->setAttributeAndModes(
                nearest ? makeStencilTest(osg::Stencil::EQUAL, sStencilFar)
                        : makeStencilTest(osg::Stencil::LEQUAL, sStencilWall),
                sForced);
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            stateSet->setMode(GL_DEPTH_CLAMP, sForced);
            return stateSet;
        }

        /// The passage's lining: drawn with the far space, where that shows, as part of the scene.
        osg::ref_ptr<osg::StateSet> makeLiningStateSet()
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(RenderBin_PortalFarSpace, "RenderBin");
            stateSet->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::LEQUAL, 0.0, 1.0, true), sForced);
            stateSet->setAttributeAndModes(makeStencilTest(osg::Stencil::EQUAL, sStencilFar), sForced);
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            // Pushed back a little: where it does lie on a real face, that one is seen, without flicker.
            const float sign = SceneUtil::AutoDepth::isReversed() ? -1.f : 1.f;
            stateSet->setAttributeAndModes(new osg::PolygonOffset(sign * 1.f, sign * 2.f), sForced);
            return stateSet;
        }

        /// Draws the wall's end where the stencil says wall, over anything.
        osg::ref_ptr<osg::StateSet> makeWallFaceStateSet()
        {
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(RenderBin_PortalFarSpace, "RenderBin");
            stateSet->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::ALWAYS, 0.0, 1.0, true), sForced);
            stateSet->setAttributeAndModes(makeStencilTest(osg::Stencil::EQUAL, sStencilWall), sForced);
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            stateSet->setMode(GL_DEPTH_CLAMP, sForced);
            return stateSet;
        }

        /// The far space's back faces, dark, where they are nearer than its front faces: the eye is then looking
        /// along the back of a wall (through the gap between this doorway and where the far building's walls begin),
        /// or from under a floor. A wall culled from behind would show the sky or the street past it; a wall has
        /// thickness, and this is it. Drawn by the meshes' own shaders (same depth, same cut-out textures), with the
        /// colour dimmed in blending.
        osg::ref_ptr<osg::StateSet> makeFarBacksStateSet()
        {
            constexpr osg::StateAttribute::GLModeValue forced = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE;
            osg::ref_ptr<osg::StateSet> stateSet = new osg::StateSet;
            stateSet->setRenderBinDetails(RenderBin_PortalFarBacks, "RenderBin");
            stateSet->setAttributeAndModes(makeStencilTest(osg::Stencil::EQUAL, sStencilFar), sForced);
            stateSet->setAttributeAndModes(new osg::CullFace(osg::CullFace::FRONT), forced);
            // Strictly nearer: a two-sided mesh's back is its front seen from the other side, at the same depth.
            stateSet->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::LESS, 0.0, 1.0, true), forced);
            stateSet->setAttributeAndModes(
                new osg::BlendFunc(osg::BlendFunc::CONSTANT_COLOR, osg::BlendFunc::ZERO), forced);
            stateSet->setAttributeAndModes(new osg::BlendColor(osg::Vec4f(0.12f, 0.12f, 0.12f, 1.f)), forced);
            return stateSet;
        }

        /// A second way into nodes that are in the scene already, for drawing them again: only cull visitors go
        /// through it. Anything else (the update traversal above all) would reach them twice a frame: their lights
        /// would be counted twice and their animations run at double speed.
        class DrawAgainGroup : public osg::Group
        {
        public:
            void traverse(osg::NodeVisitor& nv) override
            {
                if (nv.getVisitorType() == osg::NodeVisitor::CULL_VISITOR)
                    osg::Group::traverse(nv);
            }
        };

        /// Leaves out the lights: the far space's lights are found when it is drawn the first time.
        class NoLightsCallback : public SceneUtil::NodeCallback<NoLightsCallback, osg::Node*, osgUtil::CullVisitor*>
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

        /// A rectangle standing upright at @a plane along @a inward from @a center.
        osg::ref_ptr<osg::Geometry> makeDoorwayRect(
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
            geometry->setCullingActive(false);
            // With the projection the scene's shaders use (the fixed pipeline's is not the reversed-depth one).
            static const char* vertex
                = "#version 120\n"
                  "uniform mat4 projectionMatrix;\n"
                  "void main() { gl_Position = projectionMatrix * (gl_ModelViewMatrix * gl_Vertex); }\n";
            static const char* fragment = "#version 120\n"
                                          "void main() { gl_FragData[0] = vec4(" WALL_COLOUR ", 1.0); }\n";
            osg::ref_ptr<osg::Program> program = new osg::Program;
            program->setName("Door Portal Mask");
            program->addShader(new osg::Shader(osg::Shader::VERTEX, vertex));
            program->addShader(new osg::Shader(osg::Shader::FRAGMENT, fragment));
            geometry->getOrCreateStateSet()->setAttributeAndModes(program, sForced);
            return geometry;
        }

        /// Squashes everything onto the plane through @a point across @a normal, and scales it about that point.
        osg::Matrix makeFlattenMatrix(const osg::Vec3f& point, const osg::Vec3f& normal, float scale = 1.f)
        {
            osg::Matrix linear;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    linear(i, j) = scale * ((i == j ? 1.f : 0.f) - normal[i] * normal[j]);
            return osg::Matrix::translate(-point) * linear * osg::Matrix::translate(point);
        }

        /// How far the two faces of @a door's leaf, as it stands shut, are from @a point along @a normal (the lesser
        /// first). @a toSpace takes the door's space to the one @a point and @a normal are in.
        std::pair<float, float> getLeafFaces(Resource::SceneManager& sceneManager, const MWWorld::ConstPtr& door,
            const osg::Matrix& toSpace, const osg::Vec3f& point, const osg::Vec3f& normal)
        {
            const DoorShape& shape = getModelShape(sceneManager, door.getClass().getCorrectedModel(door));
            const osg::Matrix matrix
                = makeObjectMatrix(door.getCellRef().getPosition(), door.getCellRef().getScale()) * toSpace;
            osg::Vec3f low = shape.mBounds.center();
            osg::Vec3f high = low;
            low[shape.mAlongX ? 1 : 0] = shape.mLeafLow;
            high[shape.mAlongX ? 1 : 0] = shape.mLeafHigh;
            const float a = (low * matrix - point) * normal;
            const float b = (high * matrix - point) * normal;
            return { std::min(a, b), std::max(a, b) };
        }
    }

    /// Picks how the doorway is drawn by where the eye of the camera drawing it is, whatever space the player is
    /// counted in. In front of the doorway's plane, the far space shows through the doorway. Past it (the camera a
    /// step ahead of the player, or behind them once they have walked through), the eye is in the far space: that is
    /// drawn over the whole screen, and the player's space only shows through the doorway, looking back. An eye past
    /// the plane elsewhere (behind the walls beside the doorway) sees no doorway.
    class PortalModeCallback : public SceneUtil::NodeCallback<PortalModeCallback, osg::Node*, osgUtil::CullVisitor*>
    {
    public:
        PortalModeCallback(const osg::Vec3f& center, const osg::Vec3f& inward, float halfWidth, float bottom,
            float top, osg::Switch* front, osg::Switch* past, osg::Switch* frame)
            : mCenter(center)
            , mInward(inward)
            , mHalfWidth(halfWidth)
            , mBottom(bottom)
            , mTop(top)
            , mFront(front)
            , mPast(past)
            , mFrame(frame)
        {
        }

        void operator()(osg::Node* node, osgUtil::CullVisitor* cv)
        {
            const osg::Vec3f offset = cv->getEyeLocal() - mCenter;
            const float side = offset * mInward;
            static const bool debug = std::getenv("OPENMW_DOOR_PORTAL_DEBUG") != nullptr;
            if (debug && cv->getFrameStamp() != nullptr && cv->getFrameStamp()->getFrameNumber() % 30 == 0)
                Log(Debug::Info) << "DoorPortal debug: eye " << cv->getEyeLocal() << ", side " << side;
            // OPENMW_DOOR_PORTAL_NOPAST: no doorway for an eye past its plane (debug).
            static const bool noPast = std::getenv("OPENMW_DOOR_PORTAL_NOPAST") != nullptr;
            const bool past = side > -0.05f;
            if (past)
            {
                const float across = offset * (osg::Vec3f(0, 0, 1) ^ mInward);
                if (noPast || side > 512.f || std::abs(across) > mHalfWidth || offset.z() < mBottom
                    || offset.z() > mTop)
                    return;
            }
            if (past)
            {
                mFront->setAllChildrenOff();
                mPast->setAllChildrenOn();
            }
            else
            {
                mFront->setAllChildrenOn();
                mPast->setAllChildrenOff();
                // The frame around the door only counts from in the doorway, where the eye can see past the end of
                // the walls. From further away those hide it, and what is seen beside the door behind its plane is
                // the building's own, such as the round wall around a Telvanni door.
                static const float frameDistance = std::getenv("OPENMW_DOOR_PORTAL_FRAMEDIST") != nullptr
                    ? static_cast<float>(std::atof(std::getenv("OPENMW_DOOR_PORTAL_FRAMEDIST")))
                    : 48.f;
                if (side > -frameDistance)
                    mFrame->setAllChildrenOn();
                else
                    mFrame->setAllChildrenOff();
            }
            traverse(node, cv);
        }

    private:
        osg::Vec3f mCenter;
        osg::Vec3f mInward;
        float mHalfWidth;
        float mBottom;
        float mTop;
        osg::ref_ptr<osg::Switch> mFront;
        osg::ref_ptr<osg::Switch> mPast;
        osg::ref_ptr<osg::Switch> mFrame;
    };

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
            // Through the doorway is across the leaf as it stands shut; the arrival spots only say which way.
            {
                const bool alongX
                    = doorBounds.xMax() - doorBounds.xMin() >= doorBounds.yMax() - doorBounds.yMin();
                osg::Vec3f width
                    = osg::Matrix::transform3x3(osg::Vec3f(alongX ? 1.f : 0.f, alongX ? 0.f : 1.f, 0.f), doorMatrix);
                width.z() = 0.f;
                if (width.normalize() > 0.f)
                {
                    const osg::Vec3f across(-width.y(), width.x(), 0.f);
                    inward = across * inward < 0.f ? -across : across;
                }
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

            // The doorway's plane is the back face of this door's leaf: what the player's space has in front of it
            // is what is seen with the door shut, and good; behind it buildings are hollow. The far space is moved so
            // that the far door's back face lies on the same plane: all that the far space shows with its door shut,
            // such as a frame around the leaf, is past the plane. Seen from the far space the plane is the same one,
            // so the view does not change when the player is carried over, and no slab between the doors belongs
            // to neither space (OPENMW_DOOR_PORTAL_GLUE=0 keeps the doors' middles together instead).
            static const bool glue = [] {
                const char* value = std::getenv("OPENMW_DOOR_PORTAL_GLUE");
                return value == nullptr || std::string_view(value) != "0";
            }();
            if (glue)
            {
                const float nearBack
                    = getLeafFaces(sceneManager, door, osg::Matrix(), mDoorwayCenter, mInwardNormal).second;
                const float farBack
                    = getLeafFaces(sceneManager, farDoor, mFarToNear, mDoorwayCenter, mInwardNormal).first;
                mFarToNear = mFarToNear * osg::Matrix::translate(mInwardNormal * (nearBack - farBack));
                mDoorwayCenter += mInwardNormal * nearBack;
                mDoorwayOuterFace -= nearBack;
                mDoorwayInnerFace -= nearBack;
                if (std::getenv("OPENMW_DOOR_PORTAL_PROFILE") != nullptr)
                {
                    const float height = doorBounds.zMax() - doorBounds.zMin();
                    const osg::Matrix nearToFar = osg::Matrix::inverse(mFarToNear);
                    const auto log = [&](const char* name, const PassageProfile& profile) {
                        for (const PassageProfile::Row& row : profile.mRows)
                            Log(Debug::Info) << "DoorPortal profile " << name << " " << row.mDepth << ": left "
                                             << row.mLeft << " right " << row.mRight << " up " << row.mUp << " down "
                                             << row.mDown;
                    };
                    Log(Debug::Info) << "DoorPortal profile: half width " << mDoorwayHalfWidth << ", height " << height;
                    log("near", measurePassage(sceneManager, door, mDoorwayCenter, -mInwardNormal, mDoorwayHalfWidth, height));
                    log("far", measurePassage(sceneManager, farDoor, mDoorwayCenter * nearToFar,
                                   osg::Matrix::transform3x3(mInwardNormal, nearToFar), mDoorwayHalfWidth, height));
                }
                Log(Debug::Info) << "DoorPortal: doorway plane " << nearBack << " from the door's middle, far space moved "
                                 << nearBack - farBack << " (door faces " << mDoorwayOuterFace << ", "
                                 << mDoorwayInnerFace << ")";
            }
        }

        osg::ref_ptr<osg::Group> root = new osg::Group;
        root->setName("Door Portal");
        root->setNodeMask(0u);

        // The player's space ends and the far space begins at the doorway's plane, with nothing in between: the two
        // floors and the sides of the two doorways run on into each other. Only what each building keeps standing
        // in its doorway behind the door (a dark backdrop, a piece of wall) must not show. It stands a hair to
        // either side of the plane: found by rays through the doorway, and the two ends are set just clear of it.
        const osg::Matrix nearToFarSpace = osg::Matrix::inverse(mFarToNear);
        osg::ref_ptr<osg::Group> nearWalls
            = collectWalls(sceneManager, door, mDoorwayCenter, 4.f * mDoorwayHalfWidth + 256.f);
        // OPENMW_DOOR_PORTAL_LINING: how deep the lining between the two doorways is (0: none, the spaces meet at the
        // plane and the wall's end is a flat face).
        float liningDepth = std::getenv("OPENMW_DOOR_PORTAL_LINING") != nullptr
            ? static_cast<float>(std::atof(std::getenv("OPENMW_DOOR_PORTAL_LINING")))
            : 16.f;
        Contour nearOutline;
        Contour farOutline;
        osg::Vec3f liningAxis;
        std::vector<osg::ref_ptr<osg::StateSet>> farLook;
        std::vector<osg::ref_ptr<osg::StateSet>> farFloorLook;
        float maskAt = 0.f; // where the player's space ends, along the inward normal from the plane (not past it)
        float clipAt = 0.f; // where the far space begins (not before it)
        {
            const float height = (doorBounds.zMax() - doorBounds.zMin()) * door.getCellRef().getScale();
            for (const float hit : findBackdrop(*nearWalls, mDoorwayCenter, mInwardNormal, mDoorwayHalfWidth, height))
                if (hit > -3.f && hit < 0.25f)
                    maskAt = std::min(maskAt, hit - 0.25f);
            osg::ref_ptr<osg::Group> farWalls = collectWalls(
                sceneManager, farDoor, mDoorwayCenter * nearToFarSpace, 4.f * mDoorwayHalfWidth + 256.f);
            const osg::Vec3f outward = osg::Matrix::transform3x3(-mInwardNormal, nearToFarSpace);
            for (const float hit :
                findBackdrop(*farWalls, mDoorwayCenter * nearToFarSpace, outward, mDoorwayHalfWidth, height))
                if (hit > -3.f && hit < 0.25f)
                    clipAt = std::max(clipAt, 0.25f - hit);
            Log(Debug::Info) << "DoorPortal: the player's space ends " << maskAt << " from the doorway's plane, the far"
                             << " space begins " << clipAt << " from it";

            // The two doorways' outlines for the lining between them, each traced just inside its own space (where
            // its walls are sure to be) and set at the plane its space ends at, so that the lining overlaps neither.
            if (liningDepth > 0.f)
            {
                const osg::Vec3f intoFar = osg::Matrix::transform3x3(mInwardNormal, nearToFarSpace);
                nearOutline = traceContour(
                    *nearWalls, mDoorwayCenter - mInwardNormal * 2.f, mInwardNormal, mDoorwayHalfWidth, height);
                farOutline = traceContour(*farWalls, (mDoorwayCenter + mInwardNormal * 2.f) * nearToFarSpace, intoFar,
                    mDoorwayHalfWidth, height);
                const std::size_t count = nearOutline.mPoints.size();
                Log(Debug::Info) << "DoorPortal: doorway outlines: " << nearOutline.mHits << " and " << farOutline.mHits
                                 << " of " << count << " points found";
                if (nearOutline.mHits < count / 2 || farOutline.mHits < count / 2)
                    liningDepth = 0.f;
                liningAxis = mDoorwayCenter + osg::Vec3f(0, 0, 0.5f * height);
                // How the far side's wall and floor are drawn, for the lining's far half.
                const osg::Vec3f farMid = (liningAxis + mInwardNormal * 48.f) * nearToFarSpace;
                const osg::Vec3f farLateral = osg::Vec3f(0, 0, 1) ^ intoFar;
                for (const osg::Vec3f& offset : { farLateral * (mDoorwayHalfWidth + 24.f),
                         -farLateral * (mDoorwayHalfWidth + 24.f), osg::Vec3f(0, 0, 0.5f * height + 24.f),
                         farLateral * (mDoorwayHalfWidth + 56.f), -farLateral * (mDoorwayHalfWidth + 56.f) })
                {
                    farLook = findWallLook(*farWalls, farMid + offset, farMid + offset - intoFar * 112.f);
                    if (!farLook.empty())
                        break;
                }
                const osg::Vec3f farFoot = (liningAxis + mInwardNormal * 16.f) * nearToFarSpace;
                farFloorLook = findWallLook(*farWalls, farFoot, farFoot - osg::Vec3f(0, 0, height));
            }
        }
        // The far space stands back by the lining's depth: the thickness of the wall, which neither space has.
        mTunnelDepth = liningDepth;
        if (liningDepth > 0.f)
        {
            mFarToNear = mFarToNear * osg::Matrix::translate(mInwardNormal * liningDepth);
            for (osg::Vec3f& point : nearOutline.mPoints)
                point += mInwardNormal * (2.f + maskAt);
            for (osg::Vec3f& point : farOutline.mPoints)
                point = point * mFarToNear + mInwardNormal * (clipAt - 2.f);
        }

        // The door's shape in the doorway's plane: its own mesh as it stands shut, squashed flat. Its bounding box
        // is the fallback.
        osg::ref_ptr<osg::MatrixTransform> doorShape = new osg::MatrixTransform(
            doorMatrix * makeFlattenMatrix(mDoorwayCenter + mInwardNormal * maskAt, mInwardNormal));
        doorShape->setCullingActive(false);
        try
        {
            sceneManager.getInstance(door.getClass().getCorrectedModel(door), doorShape);
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "DoorPortal: using the door's box, its mesh failed to load: " << e.what();
            doorShape->removeChildren(0, doorShape->getNumChildren());
            doorShape->addChild(makeBox(doorBounds));
        }

        mLookCallback = new PortalLookCallback(mFarToNear);

        osg::BoundingBox worldDoor;
        for (unsigned int i = 0; i < 8; ++i)
            worldDoor.expandBy(doorBounds.corner(i) * doorMatrix);
        const float doorTop = worldDoor.zMax() - mDoorwayCenter.z();
        // A frame around the door in the doorway's plane. Doors rarely fill their doorways exactly, and seen from in
        // the doorway, past the end of the wall, the building is hollow. Where the player's space has nothing
        // within a door's thickness behind the frame, the frame is doorway too; where the door stands against a
        // wall, the wall stays.
        constexpr float frameMargin = 16.f;
        static const float behind = std::getenv("OPENMW_DOOR_PORTAL_BEHIND") != nullptr
            ? static_cast<float>(std::atof(std::getenv("OPENMW_DOOR_PORTAL_BEHIND")))
            : 32.f;
        const float nearDepth = std::max(0.f, mDoorwayInnerFace) + behind;
        osg::ref_ptr<osg::Geometry> frame = makeDoorwayRect(
            mDoorwayCenter, mInwardNormal, maskAt, mDoorwayHalfWidth + frameMargin, -8.f, doorTop + frameMargin);
        osg::ref_ptr<osg::Geometry> behindFrame
            = makeDoorwayRect(mDoorwayCenter, mInwardNormal, nearDepth, 8192.f, -8192.f, 8192.f);
        osg::ref_ptr<osg::Geometry> screen = makeScreenQuad(false);

        // The two spaces' doorways rarely have the same outline. The opening on to the far space is where both doors
        // would stand: the far door's shape, squashed onto the plane like this one's. What of this space's doorway
        // lies outside it is the thickness of the wall, dark, not a view past the far building's wall from behind
        // (OPENMW_DOOR_PORTAL_NOWALL: the whole doorway is the opening).
        osg::ref_ptr<osg::Node> opening;
        const osg::Vec3f lateral = osg::Vec3f(0, 0, 1) ^ mInwardNormal;
        if (std::getenv("OPENMW_DOOR_PORTAL_NOWALL") == nullptr && liningDepth == 0.f)
        {
            try
            {
                const osg::Matrix farDoorMatrix
                    = makeObjectMatrix(farDoor.getCellRef().getPosition(), farDoor.getCellRef().getScale())
                    * mFarToNear;
                const osg::BoundingBox farBounds = getDoorBounds(sceneManager, farDoor);
                float low = std::numeric_limits<float>::max(), high = -low, bottom = low, top = -low;
                for (unsigned int i = 0; farBounds.valid() && i < 8; ++i)
                {
                    const osg::Vec3f corner = farBounds.corner(i) * farDoorMatrix - mDoorwayCenter;
                    low = std::min(low, corner * lateral);
                    high = std::max(high, corner * lateral);
                    bottom = std::min(bottom, corner.z());
                    top = std::max(top, corner.z());
                }
                // Only when the doors do stand in each other's place.
                const float width = std::min(high, mDoorwayHalfWidth) - std::max(low, -mDoorwayHalfWidth);
                const float height = std::min(top, doorTop) - std::max(bottom, 0.f);
                if (farBounds.valid() && width > 0.6f * std::min(high - low, 2.f * mDoorwayHalfWidth)
                    && height > 0.6f * std::min(top - bottom, doorTop))
                {
                    osg::ref_ptr<osg::MatrixTransform> farShape = new osg::MatrixTransform(
                        farDoorMatrix * makeFlattenMatrix(mDoorwayCenter + mInwardNormal * maskAt, mInwardNormal));
                    farShape->setCullingActive(false);
                    sceneManager.getInstance(farDoor.getClass().getCorrectedModel(farDoor), farShape);
                    opening = farShape;

                }
                else
                    Log(Debug::Info) << "DoorPortal: the far door does not stand in this one's place (" << width
                                     << " by " << height << " in common): no wall around the opening";
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "DoorPortal: no shape of the far door: " << e.what();
            }
        }
        if (opening == nullptr)
            opening = makeDoorwayRect(mDoorwayCenter, mInwardNormal, maskAt, 8192.f, -8192.f, 8192.f);

        const auto addPass = [](osg::Group* parent, const char* name, osg::StateSet* stateSet, osg::Node* shape) {
            osg::ref_ptr<osg::Group> pass = new osg::Group;
            pass->setName(name);
            pass->setStateSet(stateSet);
            pass->addChild(shape);
            parent->addChild(pass);
            return pass;
        };

        // The eye in front of the doorway's plane: the doorway is the frame where the player's space is behind it
        // and hollow, and the door's shape where the player's space is behind it.
        // OPENMW_DOOR_PORTAL_NOFRAME leaves the frame out (debug).
        osg::ref_ptr<osg::Group> front = new osg::Group;
        osg::ref_ptr<osg::Switch> frameSwitch = new osg::Switch;
        front->addChild(frameSwitch);
        if (std::getenv("OPENMW_DOOR_PORTAL_NOFRAME") == nullptr)
        {
            osg::ref_ptr<osg::Group> framePasses = new osg::Group;
            addPass(framePasses, "Door Portal Frame",
                makeMaskStateSet(RenderBin_PortalMaskFrame, MaskDepth::Pass, sStencilWall), frame);
            addPass(framePasses, "Door Portal Frame Near",
                makeMaskStateSet(RenderBin_PortalMaskNear, MaskDepth::Fail, 0), behindFrame);
            frameSwitch->addChild(framePasses, false);
        }
        addPass(front, "Door Portal Door",
            makeMaskStateSet(RenderBin_PortalMaskDoor, MaskDepth::Pass, sStencilWall), doorShape);
        addPass(front, "Door Portal Opening", makeOpeningStateSet(RenderBin_PortalMaskOpening, sStencilWall), opening);
        addPass(front, "Door Portal Cap", makeCapStateSet(false), frame);

        // The eye past it: the far space everywhere, over the player's space where that is seen back through the
        // door's shape.
        osg::ref_ptr<osg::Group> past = new osg::Group;
        addPass(past, "Door Portal Screen",
            makeMaskStateSet(RenderBin_PortalMaskFrame, MaskDepth::Always, sStencilFar), screen);
        addPass(past, "Door Portal Door Behind",
            makeMaskStateSet(RenderBin_PortalMaskDoor, MaskDepth::Always, sStencilBoth), doorShape);
        addPass(past, "Door Portal Screen Cap", makeCapStateSet(true), screen);

        osg::ref_ptr<osg::Switch> frontSwitch = new osg::Switch;
        frontSwitch->addChild(front, true);
        root->addChild(frontSwitch);
        osg::ref_ptr<osg::Switch> pastSwitch = new osg::Switch;
        pastSwitch->addChild(past, false);
        root->addChild(pastSwitch);
        root->addCullCallback(new PortalModeCallback(mDoorwayCenter + mInwardNormal * maskAt, mInwardNormal, mDoorwayHalfWidth + frameMargin,
            -32.f, doorTop + frameMargin, frontSwitch, pastSwitch, frameSwitch));

        addPass(root, "Door Portal Background", makeBackgroundStateSet(sStencilFar), screen)
            ->addCullCallback(mLookCallback);
        addPass(root, "Door Portal Wall", makeBackgroundStateSet(sStencilWall), makeScreenQuad(true));
        // Where this side's doorway is larger than the far one, what is seen there is the end of this side's own
        // wall. No model has that face: it is made here, in the doorway's plane, with the texture of the wall beside
        // the door, lit as this space is (OPENMW_DOOR_PORTAL_NOWALLFACE: left dark).
        if (std::getenv("OPENMW_DOOR_PORTAL_NOWALLFACE") == nullptr)
        {
            std::vector<osg::ref_ptr<osg::StateSet>> look;
            const osg::Vec3f mid = mDoorwayCenter + osg::Vec3f(0, 0, 0.5f * doorTop) - mInwardNormal * 48.f;
            const osg::Vec3f wallLateral = osg::Vec3f(0, 0, 1) ^ mInwardNormal;
            for (const osg::Vec3f& offset : { wallLateral * (mDoorwayHalfWidth + 24.f),
                     -wallLateral * (mDoorwayHalfWidth + 24.f), osg::Vec3f(0, 0, 0.5f * doorTop + 24.f),
                     wallLateral * (mDoorwayHalfWidth + 56.f), -wallLateral * (mDoorwayHalfWidth + 56.f) })
            {
                look = findWallLook(*nearWalls, mid + offset, mid + offset + mInwardNormal * 112.f);
                if (!look.empty())
                    break;
            }
            if (!look.empty() && liningDepth > 0.f)
            {
                // The lining: from this doorway's outline to the far one's. Its near half is drawn as this side's
                // wall beside the door (the floor: as the floor in front of it) and lit by this space; its far half
                // as the far side's, in the far space's light. From either side the wall one stands by runs on to
                // the middle of the passage.
                const osg::Vec3f foot = liningAxis - mInwardNormal * 16.f;
                std::vector<osg::ref_ptr<osg::StateSet>> floorLook
                    = findWallLook(*nearWalls, foot, foot - osg::Vec3f(0, 0, doorTop));
                if (floorLook.empty())
                    floorLook = look;
                if (farLook.empty())
                    farLook = look;
                if (farFloorLook.empty())
                    farFloorLook = farLook;
                Contour middle = nearOutline;
                for (std::size_t k = 0; k < middle.mPoints.size(); ++k)
                {
                    middle.mPoints[k] = (nearOutline.mPoints[k] + farOutline.mPoints[k]) * 0.5f;
                    middle.mFound[k] = nearOutline.mFound[k] && farOutline.mFound[k];
                }
                const auto addHalf = [&](const Contour& from, const Contour& to,
                                         const std::vector<osg::ref_ptr<osg::StateSet>>& wallLook,
                                         const std::vector<osg::ref_ptr<osg::StateSet>>& groundLook, bool far) {
                    osg::ref_ptr<osg::Group> half = new osg::Group;
                    if (osg::ref_ptr<osg::Geometry> sides = makeLining(from, to, liningAxis, mInwardNormal, false))
                        half->addChild(wrapLook(sides, wallLook));
                    if (osg::ref_ptr<osg::Geometry> floor = makeLining(from, to, liningAxis, mInwardNormal, true))
                        half->addChild(wrapLook(floor, groundLook));
                    osg::ref_ptr<osg::Group> lit = new osg::Group;
                    lit->addCullCallback(new SceneUtil::LightListCallback);
                    lit->addChild(half);
                    osg::Group* pass = addPass(root, far ? "Door Portal Far Lining" : "Door Portal Lining",
                        makeLiningStateSet(), lit);
                    if (far)
                        pass->addCullCallback(mLookCallback);
                };
                addHalf(nearOutline, middle, look, floorLook, false);
                addHalf(middle, farOutline, farLook, farFloorLook, true);
                Log(Debug::Info) << "DoorPortal: lining " << liningDepth << " deep between the doorways";
            }
            else if (!look.empty())
            {
                // Drawn as that wall is: under copies of its state sets.
                osg::ref_ptr<osg::Node> face = makeWallFace(mDoorwayCenter, mInwardNormal, maskAt,
                    mDoorwayHalfWidth + frameMargin, -8.f, doorTop + frameMargin);
                face = wrapLook(face, look);
                addPass(root, "Door Portal Wall Face", makeWallFaceStateSet(), face)
                    ->addCullCallback(new SceneUtil::LightListCallback);
                Log(Debug::Info) << "DoorPortal: wall face drawn like the wall beside the door (" << look.size()
                                 << " state sets)";
            }
            else
                Log(Debug::Info) << "DoorPortal: no wall beside the door to take a texture from";
        }
        // Where the player's space is seen back through the door's shape it stays as drawn, depth too: all the far
        // space has that way is on the wrong side of the doorway's plane, and clipped.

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

        // The far space ends at the doorway's plane: what of it lies on this side, such as the dark backdrop that
        // rooms keep behind their doors, would show in front of the doorway. Not the sky, nor the far door.
        std::vector<osg::ref_ptr<osg::Node>> farObjects;
        for (unsigned int c = 0; c < farSpace->getNumChildren(); ++c)
        {
            osg::Node* child = farSpace->getChild(c);
            if (child != mSkyRoot.get() && child != mFarDoorNode.get())
                farObjects.push_back(child);
        }
        const osg::Matrix nearToFar = osg::Matrix::inverse(mFarToNear);
        const osg::Plane clipPlane(
            osg::Matrix::transform3x3(mInwardNormal, nearToFar),
            (mDoorwayCenter + mInwardNormal * (clipAt + mTunnelDepth)) * nearToFar);
        // Not plane 0, which the water's reflection uses.
        osg::ref_ptr<osg::ClipNode> clip = new osg::ClipNode;
        clip->addClipPlane(new osg::ClipPlane(1, clipPlane));
        // OPENMW_DOOR_PORTAL_NOCLIP leaves the far space unclipped (debug).
        static const bool noClip = std::getenv("OPENMW_DOOR_PORTAL_NOCLIP") != nullptr;
        clip->setLocalStateSetModes(noClip ? osg::StateAttribute::OFF : osg::StateAttribute::ON);
        clip->setCullingActive(false);
        for (const osg::ref_ptr<osg::Node>& object : farObjects)
        {
            farSpace->removeChild(object);
            clip->addChild(object);
        }
        farSpace->addChild(clip);
        // OPENMW_DOOR_PORTAL_NOBACKS: no dark backs of the far space's walls (debug).
        if (std::getenv("OPENMW_DOOR_PORTAL_NOBACKS") == nullptr)
        {
            osg::ref_ptr<osg::MatrixTransform> backs = new osg::MatrixTransform(mFarToNear);
            backs->setName("Door Portal Far Space Backs");
            backs->setStateSet(makeFarBacksStateSet());
            backs->addCullCallback(mLookCallback);
            // On a node of its own: a callback added to a node that has one is chained to that callback, and the
            // look callback is on the far space too.
            osg::ref_ptr<osg::Group> again = new DrawAgainGroup;
            again->addCullCallback(new NoLightsCallback);
            again->addChild(clip);
            backs->addChild(again);
            root->addChild(backs);
        }
        // OPENMW_DOOR_PORTAL_NOFAR draws nothing of the far space (debug: with BGDEBUG, shows the mask).
        if (std::getenv("OPENMW_DOOR_PORTAL_NOFAR") != nullptr)
            farSpace->setNodeMask(0u);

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
