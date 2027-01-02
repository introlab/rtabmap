/*
Copyright (c) 2010-2023, Mathieu Labbe - IntRoLab - Universite de Sherbrooke
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of the Universite de Sherbrooke nor the
      names of its contributors may be used to endorse or promote products
      derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include <gtest/gtest.h>
#include <rtabmap/core/Version.h>

#ifdef RTABMAP_OPENVDB

#include <rtabmap/core/LaserScan.h>
#include <rtabmap/core/LocalGrid.h>
#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/Transform.h>
#include <rtabmap/core/global_map/VDBMap.h>
#include <rtabmap/core/util3d.h>
#include <rtabmap/utilite/UConversion.h>

#include <opencv2/core.hpp>
#include <pcl/common/io.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

namespace {

const float kCellSize = 0.05f;

uint64_t packKey(int x, int y, int z)
{
	return (uint64_t)(uint32_t)(x + 100000) << 40 |
			(uint64_t)(uint32_t)(y + 100000) << 20 |
			(uint64_t)(uint32_t)(z + 100000);
}

void addPoint(cv::Mat & mat, unsigned int & col, float x, float y, float z, bool rgb, unsigned char r = 0, unsigned char g = 0, unsigned char b = 0)
{
	mat.at<float>(0, col) = x;
	mat.at<float>(0, col + 1) = y;
	mat.at<float>(0, col + 2) = z;
	if(rgb)
	{
		mat.at<float>(0, col + 3) = rtabmap::LaserScan::packRGB(r, g, b);
		col += 4;
	}
	else
	{
		col += 3;
	}
}

cv::Mat makeCloud(const std::vector<std::array<float, 6>> & points, bool rgb)
{
	cv::Mat cloud(1, (int)points.size(), CV_32FC(rgb ? 4 : 3));
	unsigned int col = 0;
	for(const auto & p : points)
	{
		addPoint(cloud, col, p[0], p[1], p[2], rgb, (unsigned char)p[3], (unsigned char)p[4], (unsigned char)p[5]);
	}
	return cloud;
}

std::map<uint64_t, uint32_t> scanToCells(const cv::Mat & scan)
{
	std::map<uint64_t, uint32_t> cells;
	if(scan.empty())
	{
		return cells;
	}
	const int channels = scan.channels();
	for(int i = 0; i < scan.cols; ++i)
	{
		const float x = scan.at<float>(0, i * channels);
		const float y = scan.at<float>(0, i * channels + 1);
		const float z = scan.at<float>(0, i * channels + 2);
		const int kx = (int)std::floor(x / kCellSize + 1e-3f);
		const int ky = (int)std::floor(y / kCellSize + 1e-3f);
		const int kz = (int)std::floor(z / kCellSize + 1e-3f);
		uint32_t rgb = 0xFF000000u;
		if(channels > 3)
		{
			unsigned char r = 0;
			unsigned char g = 0;
			unsigned char b = 0;
			rtabmap::LaserScan::unpackRGB(scan.at<float>(0, i * channels + 3), r, g, b);
			rgb = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
		}
		cells[packKey(kx, ky, kz)] = rgb;
	}
	return cells;
}

struct Scene
{
	std::vector<std::array<float, 6>> ground;
	std::vector<std::array<float, 6>> obstacles;
};

struct Cells
{
	cv::Mat ground;
	cv::Mat obstacles;
	cv::Mat empty;
};

Cells runVDBMap(const Scene & scene, bool rgb, float rangeMax, float localCellSize = kCellSize)
{
	rtabmap::ParametersMap parameters;
	parameters.insert(std::make_pair(rtabmap::Parameters::kGridCellSize(), uNumber2Str(kCellSize)));
	parameters.insert(std::make_pair(rtabmap::Parameters::kGridRangeMax(), uNumber2Str(rangeMax)));
	parameters.insert(std::make_pair(rtabmap::Parameters::kGridRayTracing(), uNumber2Str(true)));

	rtabmap::LocalGridCache cache;
	cache.add(1, makeCloud(scene.ground, rgb), makeCloud(scene.obstacles, rgb), cv::Mat(), localCellSize, cv::Point3f(0.025f, 0.025f, 1.225f));
	std::map<int, rtabmap::Transform> poses;
	poses.insert(std::make_pair(1, rtabmap::Transform::getIdentity()));

	pcl::IndicesPtr groundIndices(new std::vector<int>);
	pcl::IndicesPtr obstaclesIndices(new std::vector<int>);
	pcl::IndicesPtr emptyIndices(new std::vector<int>);
	rtabmap::VDBMap map(&cache, parameters);
	map.update(poses);
	pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud = map.createCloud(obstaclesIndices.get(), emptyIndices.get(), groundIndices.get());

	Cells cells;
	if(rgb)
	{
		cells.ground = rtabmap::util3d::laserScanFromPointCloud(*cloud, groundIndices).data();
		cells.obstacles = rtabmap::util3d::laserScanFromPointCloud(*cloud, obstaclesIndices).data();
		cells.empty = rtabmap::util3d::laserScanFromPointCloud(*cloud, emptyIndices).data();
	}
	else
	{
		pcl::PointCloud<pcl::PointXYZ>::Ptr cloudXYZ(new pcl::PointCloud<pcl::PointXYZ>);
		pcl::copyPointCloud(*cloud, *cloudXYZ);
		cells.ground = rtabmap::util3d::laserScanFromPointCloud(*cloudXYZ, groundIndices).data();
		cells.obstacles = rtabmap::util3d::laserScanFromPointCloud(*cloudXYZ, obstaclesIndices).data();
		cells.empty = rtabmap::util3d::laserScanFromPointCloud(*cloudXYZ, emptyIndices).data();
	}
	return cells;
}

} // anonymous namespace

TEST(VDBMapTest, RayTracingClipsFreeSpaceWithoutAddingObstacle)
{
	Scene scene;
	scene.obstacles.push_back({0.225f, 0.025f, 1.225f, 0, 0, 0});

	const Cells full = runVDBMap(scene, false, 0.f);
	const auto obstacles = scanToCells(full.obstacles);
	ASSERT_EQ(obstacles.size(), 1u);
	EXPECT_EQ(obstacles.begin()->first, packKey(4, 0, 24));
	const auto fullEmpty = scanToCells(full.empty);
	ASSERT_EQ(fullEmpty.size(), 4u);
	for(int x = 0; x < 4; ++x)
	{
		EXPECT_EQ(fullEmpty.count(packKey(x, 0, 24)), 1u);
	}

	const Cells clipped = runVDBMap(scene, false, 0.12f);
	EXPECT_TRUE(clipped.obstacles.empty());
	const auto clippedEmpty = scanToCells(clipped.empty);
	ASSERT_EQ(clippedEmpty.size(), 3u);
	for(int x = 0; x < 3; ++x)
	{
		EXPECT_EQ(clippedEmpty.count(packKey(x, 0, 24)), 1u);
	}
}

TEST(VDBMapTest, PreservesColorWhenGroundBecomesObstacle)
{
	Scene scene;
	scene.ground.push_back({0.02f, 0.02f, 0.02f, 0, 0, 0});
	scene.obstacles.push_back({0.02f, 0.02f, 0.02f, 255, 255, 255});
	scene.obstacles.push_back({0.12f, 0.02f, 0.02f, 254, 129, 67});

	const Cells cells = runVDBMap(scene, true, 0.0f);
	EXPECT_TRUE(cells.ground.empty());

	const auto obstacles = scanToCells(cells.obstacles);
	const std::map<uint64_t, uint32_t> expectedObstacles = {
		{packKey(0, 0, 0), 0x000000u},
		{packKey(2, 0, 0), 0xFE8143u}
	};
	EXPECT_EQ(obstacles, expectedObstacles);

	const auto empty = scanToCells(cells.empty);
	ASSERT_FALSE(empty.empty());
	EXPECT_EQ(empty.begin()->second, 0xFFFFFFu);
}

TEST(VDBMapTest, AssemblesLocalGridAtDifferentResolution)
{
	Scene scene;
	scene.obstacles.push_back({0.12f, 0.02f, 0.02f, 254, 129, 67});

	const Cells cells = runVDBMap(scene, true, 0.0f, 2 * kCellSize);
	const auto obstacles = scanToCells(cells.obstacles);
	ASSERT_EQ(obstacles.size(), 1u);
	EXPECT_EQ(obstacles.begin()->first, packKey(2, 0, 0));
	EXPECT_FALSE(cells.empty.empty());
}

#else

TEST(VDBMapTest, RequiresOpenVDB)
{
	GTEST_SKIP() << "requires rtabmap built with OpenVDB";
}

#endif
