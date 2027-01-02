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

#if defined(RTABMAP_OCTOMAP) && defined(RTABMAP_OPENVDB)

#include <rtabmap/core/LaserScan.h>
#include <rtabmap/core/LocalGrid.h>
#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/Transform.h>
#include <rtabmap/core/global_map/OctoMap.h>
#include <rtabmap/core/global_map/VDBMap.h>
#include <rtabmap/utilite/UConversion.h>
#include <rtabmap/utilite/UTimer.h>

#include <opencv2/core.hpp>

#include <array>
#include <cmath>
#include <iostream>
#include <map>
#include <random>
#include <utility>
#include <vector>

namespace {

cv::Mat packPoints(const std::vector<std::array<float, 4>> & points)
{
	cv::Mat data(1, (int)points.size(), CV_32FC4);
	unsigned int col = 0;
	for(const auto & p : points)
	{
		data.at<float>(0, col++) = p[0];
		data.at<float>(0, col++) = p[1];
		data.at<float>(0, col++) = p[2];
		data.at<float>(0, col++) = p[3];
	}
	return data;
}

// A room-sized local grid seen from (0, 0, 1.5): a ground plane, four walls,
// a few pillars and some random clutter, simulating the output of the local
// obstacle segmentation on an RGBD scan.
cv::Mat makeGroundCloud(float cellSize, float range)
{
	std::vector<std::array<float, 4>> points;
	const float step = cellSize * 0.75f;
	for(float x = -range; x <= range; x += step)
	{
		for(float y = -range; y <= range; y += step)
		{
			points.push_back({x, y, 0.01f, rtabmap::LaserScan::packRGB(100, 150, 100)});
		}
	}
	return packPoints(points);
}

cv::Mat makeObstaclesCloud(float cellSize, float range, unsigned int seed)
{
	std::vector<std::array<float, 4>> points;
	const float step = cellSize * 0.75f;
	for(float x = -range; x <= range; x += step)
	{
		for(float z = 0.0f; z <= 2.5f; z += step)
		{
			points.push_back({x, range, z, rtabmap::LaserScan::packRGB(180, 80, 80)});
			points.push_back({x, -range, z, rtabmap::LaserScan::packRGB(180, 80, 80)});
			points.push_back({range, x, z, rtabmap::LaserScan::packRGB(180, 80, 80)});
			points.push_back({-range, x, z, rtabmap::LaserScan::packRGB(180, 80, 80)});
		}
	}
	std::mt19937 generator(seed);
	std::uniform_real_distribution<float> uniform(-range + 0.5f, range - 0.5f);
	for(int i = 0; i < 8; ++i)
	{
		const float px = uniform(generator);
		const float py = uniform(generator);
		for(float z = 0.0f; z <= 2.0f; z += step)
		{
			for(float a = 0.0f; a < 2.0f * (float)M_PI; a += 0.3f)
			{
				points.push_back({px + 0.1f * std::cos(a), py + 0.1f * std::sin(a), z, rtabmap::LaserScan::packRGB(80, 80, 180)});
			}
		}
	}
	for(int i = 0; i < 1000; ++i)
	{
		points.push_back({uniform(generator), uniform(generator), uniform(generator) * 0.5f + 0.2f, rtabmap::LaserScan::packRGB(120, 120, 120)});
	}
	return packPoints(points);
}

struct CellCounts
{
	int ground = 0;
	int obstacles = 0;
	int empty = 0;
};

// Ray trace the local grid as the single node of a global map assembled with an identity pose,
// like LocalGridMaker does.
CellCounts runOctoMap(const cv::Mat & ground, const cv::Mat & obstacles, const cv::Point3f & viewPoint, float cellSize, float rangeMax)
{
	rtabmap::ParametersMap parameters;
	parameters.insert(std::make_pair(rtabmap::Parameters::kGridCellSize(), uNumber2Str(cellSize)));
	parameters.insert(std::make_pair(rtabmap::Parameters::kGridRangeMax(), uNumber2Str(rangeMax)));
	parameters.insert(std::make_pair(rtabmap::Parameters::kGridRayTracing(), uNumber2Str(true)));

	rtabmap::LocalGridCache cache;
	cache.add(1, ground, obstacles, cv::Mat(), cellSize, viewPoint);
	std::map<int, rtabmap::Transform> poses;
	poses.insert(std::make_pair(1, rtabmap::Transform::getIdentity()));

	pcl::IndicesPtr groundIndices(new std::vector<int>);
	pcl::IndicesPtr obstaclesIndices(new std::vector<int>);
	pcl::IndicesPtr emptyIndices(new std::vector<int>);
	rtabmap::OctoMap map(&cache, parameters);
	map.update(poses);
	map.createCloud(0, obstaclesIndices.get(), emptyIndices.get(), groundIndices.get());

	CellCounts counts;
	counts.ground = (int)groundIndices->size();
	counts.obstacles = (int)obstaclesIndices->size();
	counts.empty = (int)emptyIndices->size();
	return counts;
}

CellCounts runVDBMap(const cv::Mat & ground, const cv::Mat & obstacles, const cv::Point3f & viewPoint, float cellSize, float rangeMax)
{
	rtabmap::ParametersMap parameters;
	parameters.insert(std::make_pair(rtabmap::Parameters::kGridCellSize(), uNumber2Str(cellSize)));
	parameters.insert(std::make_pair(rtabmap::Parameters::kGridRangeMax(), uNumber2Str(rangeMax)));
	parameters.insert(std::make_pair(rtabmap::Parameters::kGridRayTracing(), uNumber2Str(true)));

	rtabmap::LocalGridCache cache;
	cache.add(1, ground, obstacles, cv::Mat(), cellSize, viewPoint);
	std::map<int, rtabmap::Transform> poses;
	poses.insert(std::make_pair(1, rtabmap::Transform::getIdentity()));

	pcl::IndicesPtr groundIndices(new std::vector<int>);
	pcl::IndicesPtr obstaclesIndices(new std::vector<int>);
	pcl::IndicesPtr emptyIndices(new std::vector<int>);
	rtabmap::VDBMap map(&cache, parameters);
	map.update(poses);
	map.createCloud(obstaclesIndices.get(), emptyIndices.get(), groundIndices.get());

	CellCounts counts;
	counts.ground = (int)groundIndices->size();
	counts.obstacles = (int)obstaclesIndices->size();
	counts.empty = (int)emptyIndices->size();
	return counts;
}

void benchmark(const char * name,
		CellCounts (*function)(const cv::Mat &, const cv::Mat &, const cv::Point3f &, float, float),
		const cv::Mat & ground,
		const cv::Mat & obstacles,
		const cv::Point3f & viewPoint,
		float cellSize,
		float rangeMax,
		int iterations)
{
	const CellCounts counts = function(ground, obstacles, viewPoint, cellSize, rangeMax);

	UTimer timer;
	timer.start();
	for(int i = 0; i < iterations; ++i)
	{
		const CellCounts result = function(ground, obstacles, viewPoint, cellSize, rangeMax);
		EXPECT_GT(result.ground, 0);
		EXPECT_GT(result.obstacles, 0);
		EXPECT_GT(result.empty, 0);
	}
	const double time = timer.ticks() / iterations;

	std::cout << "[          ] " << name << ": "
			  << ground.cols << " ground + " << obstacles.cols << " obstacle points -> "
			  << counts.ground << " ground, " << counts.obstacles << " obstacle, "
			  << counts.empty << " empty cells, " << time << " s/run" << std::endl;
}

} // anonymous namespace

TEST(RayTracingPerfTest, OctoMapVsVDBMap)
{
	const float cellSize = 0.05f;
	const float range = 4.0f;
	const cv::Point3f viewPoint(0.f, 0.f, 1.5f);

	const cv::Mat ground = makeGroundCloud(cellSize, range);
	const cv::Mat obstacles = makeObstaclesCloud(cellSize, range, 42);

	benchmark("OctoMap ", runOctoMap, ground, obstacles, viewPoint, cellSize, 0.0f, 5);
	benchmark("VDBMap ", runVDBMap, ground, obstacles, viewPoint, cellSize, 0.0f, 5);
}

#else

TEST(RayTracingPerfTest, OctoMapVsVDBMap)
{
	GTEST_SKIP() << "requires rtabmap built with both OctoMap and OpenVDB";
}

#endif
