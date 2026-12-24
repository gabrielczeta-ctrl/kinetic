#include <components/detournavigator/debug.hpp>
#include <components/detournavigator/gettilespositions.hpp>
#include <components/detournavigator/settings.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>

#include <osg/Matrixd>
#include <osg/Quat>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace
{
    using namespace testing;
    using namespace DetourNavigator;

    struct CollectTilesPositions
    {
        std::vector<TilePosition>& mTilesPositions;

        void operator()(const TilePosition& value) { mTilesPositions.push_back(value); }
    };

    struct DetourNavigatorGetTilesPositionsTest : Test
    {
        RecastSettings mSettings;
        std::vector<TilePosition> mTilesPositions;
        CollectTilesPositions mCollect{ mTilesPositions };

        DetourNavigatorGetTilesPositionsTest()
        {
            mSettings.mBorderSize = 0;
            mSettings.mCellSize = 0.5;
            mSettings.mRecastScaleFactor = 1;
            mSettings.mTileSize = 64;
        }
    };

    TEST_F(DetourNavigatorGetTilesPositionsTest, for_object_in_single_tile_should_return_one_tile)
    {
        getTilesPositions(makeTilesPositionsRange(osg::Vec2f(2, 2), osg::Vec2f(31, 31), mSettings), mCollect);

        EXPECT_THAT(mTilesPositions, ElementsAre(TilePosition(0, 0)));
    }

    TEST_F(DetourNavigatorGetTilesPositionsTest, for_object_with_x_bounds_in_two_tiles_should_return_two_tiles)
    {
        getTilesPositions(makeTilesPositionsRange(osg::Vec2f(0, 0), osg::Vec2f(32, 31), mSettings), mCollect);

        EXPECT_THAT(mTilesPositions, ElementsAre(TilePosition(0, 0), TilePosition(1, 0)));
    }

    TEST_F(DetourNavigatorGetTilesPositionsTest, for_object_with_y_bounds_in_two_tiles_should_return_two_tiles)
    {
        getTilesPositions(makeTilesPositionsRange(osg::Vec2f(0, 0), osg::Vec2f(31, 32), mSettings), mCollect);

        EXPECT_THAT(mTilesPositions, ElementsAre(TilePosition(0, 0), TilePosition(0, 1)));
    }

    TEST_F(DetourNavigatorGetTilesPositionsTest, tiling_works_only_for_x_and_y_coordinates)
    {
        getTilesPositions(makeTilesPositionsRange(osg::Vec2f(0, 0), osg::Vec2f(31, 31), mSettings), mCollect);

        EXPECT_THAT(mTilesPositions, ElementsAre(TilePosition(0, 0)));
    }

    TEST_F(DetourNavigatorGetTilesPositionsTest, tiling_should_work_with_negative_coordinates)
    {
        getTilesPositions(makeTilesPositionsRange(osg::Vec2f(-31, -31), osg::Vec2f(31, 31), mSettings), mCollect);

        EXPECT_THAT(mTilesPositions,
            ElementsAre(TilePosition(-1, -1), TilePosition(-1, 0), TilePosition(0, -1), TilePosition(0, 0)));
    }

    TEST_F(DetourNavigatorGetTilesPositionsTest, border_size_should_extend_tile_bounds)
    {
        mSettings.mBorderSize = 1;

        getTilesPositions(makeTilesPositionsRange(osg::Vec2f(0, 0), osg::Vec2f(31.5, 31.5), mSettings), mCollect);

        EXPECT_THAT(mTilesPositions,
            ElementsAre(TilePosition(-1, -1), TilePosition(-1, 0), TilePosition(-1, 1), TilePosition(0, -1),
                TilePosition(0, 0), TilePosition(0, 1), TilePosition(1, -1), TilePosition(1, 0), TilePosition(1, 1)));
    }

    TEST_F(DetourNavigatorGetTilesPositionsTest, should_apply_recast_scale_factor)
    {
        mSettings.mRecastScaleFactor = 0.5;

        getTilesPositions(makeTilesPositionsRange(osg::Vec2f(0, 0), osg::Vec2f(32, 32), mSettings), mCollect);

        EXPECT_THAT(mTilesPositions, ElementsAre(TilePosition(0, 0)));
    }

    struct TilesPositionsRangeParams
    {
        TilesPositionsRange mA;
        TilesPositionsRange mB;
        TilesPositionsRange mResult;
    };

    struct DetourNavigatorGetIntersectionTest : TestWithParam<TilesPositionsRangeParams>
    {
    };

    TEST_P(DetourNavigatorGetIntersectionTest, should_return_expected_result)
    {
        EXPECT_EQ(getIntersection(GetParam().mA, GetParam().mB), GetParam().mResult);
        EXPECT_EQ(getIntersection(GetParam().mB, GetParam().mA), GetParam().mResult);
    }

    const TilesPositionsRangeParams getIntersectionParams[] = {
        { .mA = TilesPositionsRange{}, .mB = TilesPositionsRange{}, .mResult = TilesPositionsRange{} },
        {
            .mA = TilesPositionsRange{ .mBegin = TilePosition{ 0, 0 }, .mEnd = TilePosition{ 2, 2 } },
            .mB = TilesPositionsRange{ .mBegin = TilePosition{ 1, 1 }, .mEnd = TilePosition{ 3, 3 } },
            .mResult = TilesPositionsRange{ .mBegin = TilePosition{ 1, 1 }, .mEnd = TilePosition{ 2, 2 } },
        },
        {
            .mA = TilesPositionsRange{ .mBegin = TilePosition{ 0, 0 }, .mEnd = TilePosition{ 1, 1 } },
            .mB = TilesPositionsRange{ .mBegin = TilePosition{ 2, 2 }, .mEnd = TilePosition{ 3, 3 } },
            .mResult = TilesPositionsRange{},
        },
        {
            .mA = TilesPositionsRange{ .mBegin = TilePosition{ 0, 0 }, .mEnd = TilePosition{ 1, 1 } },
            .mB = TilesPositionsRange{ .mBegin = TilePosition{ 1, 1 }, .mEnd = TilePosition{ 2, 2 } },
            .mResult = TilesPositionsRange{ .mBegin = TilePosition{ 1, 1 }, .mEnd = TilePosition{ 1, 1 } },
        },
        {
            .mA = TilesPositionsRange{ .mBegin = TilePosition{ 0, 0 }, .mEnd = TilePosition{ 1, 1 } },
            .mB = TilesPositionsRange{ .mBegin = TilePosition{ 0, 2 }, .mEnd = TilePosition{ 3, 3 } },
            .mResult = TilesPositionsRange{},
        },
        {
            .mA = TilesPositionsRange{ .mBegin = TilePosition{ 0, 0 }, .mEnd = TilePosition{ 1, 1 } },
            .mB = TilesPositionsRange{ .mBegin = TilePosition{ 2, 0 }, .mEnd = TilePosition{ 3, 3 } },
            .mResult = TilesPositionsRange{},
        },
    };

    INSTANTIATE_TEST_SUITE_P(
        GetIntersectionParams, DetourNavigatorGetIntersectionTest, ValuesIn(getIntersectionParams));

    struct DetourNavigatorGetUnionTest : TestWithParam<TilesPositionsRangeParams>
    {
    };

    TEST_P(DetourNavigatorGetUnionTest, should_return_expected_result)
    {
        EXPECT_EQ(getUnion(GetParam().mA, GetParam().mB), GetParam().mResult);
        EXPECT_EQ(getUnion(GetParam().mB, GetParam().mA), GetParam().mResult);
    }

    const TilesPositionsRangeParams getUnionParams[] = {
        { .mA = TilesPositionsRange{}, .mB = TilesPositionsRange{}, .mResult = TilesPositionsRange{} },
        {
            .mA = TilesPositionsRange{ .mBegin = TilePosition{ 0, 0 }, .mEnd = TilePosition{ 2, 2 } },
            .mB = TilesPositionsRange{ .mBegin = TilePosition{ 1, 1 }, .mEnd = TilePosition{ 3, 3 } },
            .mResult = TilesPositionsRange{ .mBegin = TilePosition{ 0, 0 }, .mEnd = TilePosition{ 3, 3 } },
        },
        {
            .mA = TilesPositionsRange{ .mBegin = TilePosition{ 0, 0 }, .mEnd = TilePosition{ 1, 1 } },
            .mB = TilesPositionsRange{ .mBegin = TilePosition{ 1, 1 }, .mEnd = TilePosition{ 2, 2 } },
            .mResult = TilesPositionsRange{ .mBegin = TilePosition{ 0, 0 }, .mEnd = TilePosition{ 2, 2 } },
        },
    };

    INSTANTIATE_TEST_SUITE_P(GetUnionParams, DetourNavigatorGetUnionTest, ValuesIn(getUnionParams));

    TEST_F(DetourNavigatorGetTilesPositionsTest, offset_bridge_shape_should_map_to_actual_world_tile)
    {
        // Reproduces Balmora South Bridge (ex_hlaalu_bridge_04.nif): RootCollisionNode
        // mesh vertices live around Y=[-834,-578] while its child NiTriShape translates
        // by (+64.17, +706.12, +125.23), yielding a Jolt RotatedTranslatedShape with
        // non-zero GetCenterOfMass(). Previously PhysicsSystemHelpers::getAabb passed
        // the origin transform instead of COM transform to GetWorldSpaceBounds, shifting
        // the west bridge 706 u south into tile (-24,-24) and leaving tile (-24,-23)
        // with no navmesh across the west bridge ramp.
        JPH::MeshShapeSettings meshSettings;
        meshSettings.SetEmbedded();
        meshSettings.mTriangleVertices.push_back(JPH::Float3(-240.4f, -834.1f, 32.5f));
        meshSettings.mTriangleVertices.push_back(JPH::Float3(63.8f, -834.1f, 130.8f));
        meshSettings.mTriangleVertices.push_back(JPH::Float3(63.8f, -578.1f, 130.8f));
        meshSettings.mTriangleVertices.push_back(JPH::Float3(-240.4f, -578.1f, 32.5f));
        meshSettings.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));
        meshSettings.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 2, 3));
        const JPH::RefConst<JPH::Shape> mesh = meshSettings.Create().Get();

        JPH::StaticCompoundShapeSettings compoundSettings;
        compoundSettings.SetEmbedded();
        compoundSettings.AddShape(JPH::Vec3(64.17f, 706.12f, 125.23f), JPH::Quat::sIdentity(), mesh);
        const JPH::RefConst<JPH::Shape> bridgeShape = compoundSettings.Create().Get();

        RecastSettings worldSettings;
        worldSettings.mRecastScaleFactor = 1.0f / 34.0f;
        worldSettings.mCellSize = 0.2f;
        worldSettings.mTileSize = 128;
        worldSettings.mBorderSize = 16;

        // West bridge piece at (-20416, -19840, 32), rotZ = 0 -> world Y=[-19968,-19712] -> tile (-24,-23)
        const osg::Matrixd westTransform = osg::Matrixd::translate(osg::Vec3d(-20416.0, -19840.0, 32.0));
        std::vector<TilePosition> westTiles;
        getTilesPositions(makeTilesPositionsRange(*bridgeShape, westTransform, worldSettings),
            CollectTilesPositions{ westTiles });
        EXPECT_THAT(westTiles, Contains(TilePosition(-24, -23)));

        // East bridge piece at (-19648, -19840, 32), rotZ = PI -> world Y=[-19968,-19712] -> tile (-23,-23), NOT (-23,-22)
        osg::Matrixd eastTransform;
        eastTransform.makeRotate(osg::Quat(osg::PI, osg::Vec3d(0.0, 0.0, 1.0)));
        eastTransform.setTrans(osg::Vec3d(-19648.0, -19840.0, 32.0));
        std::vector<TilePosition> eastTiles;
        getTilesPositions(makeTilesPositionsRange(*bridgeShape, eastTransform, worldSettings),
            CollectTilesPositions{ eastTiles });
        EXPECT_THAT(eastTiles, Contains(TilePosition(-23, -23)));
        EXPECT_THAT(eastTiles, Not(Contains(TilePosition(-23, -22))));
    }

    TEST_F(DetourNavigatorGetTilesPositionsTest, scaled_shape_should_expand_tile_range)
    {
        JPH::BoxShape box(JPH::Vec3(10.0f, 10.0f, 10.0f));
        box.SetEmbedded();
        const osg::Matrixd transform
            = osg::Matrixd::scale(osg::Vec3d(3.0, 1.0, 1.0)) * osg::Matrixd::translate(osg::Vec3d(16.0, 16.0, 0.0));
        getTilesPositions(makeTilesPositionsRange(box, transform, mSettings), mCollect);
        EXPECT_THAT(mTilesPositions, ElementsAre(TilePosition(-1, 0), TilePosition(0, 0), TilePosition(1, 0)));
    }
}
