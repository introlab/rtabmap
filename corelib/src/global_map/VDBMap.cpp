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

#include <rtabmap/core/global_map/VDBMap.h>
#include <rtabmap/core/LaserScan.h>
#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/util3d.h>
#include <rtabmap/utilite/ULogger.h>

#include <openvdb/math/DDA.h>
#include <openvdb/math/Ray.h>
#include <pcl/common/transforms.h>

#include <cstdint>
#include <map>

namespace rtabmap {

namespace {

const int kCellTypeShift = 24;
const int32_t kCellColorMask = 0x00FFFFFF;

} // namespace

VDBMap::VDBMap(const LocalGridCache * cache, const ParametersMap & parameters) :
		GlobalMap(cache, parameters),
		cellGrid_(kTypeUnknown),
		rangeMax_(Parameters::defaultGridRangeMax()),
		rayTracing_(Parameters::defaultGridRayTracing())
{
	openvdb::initialize();

	openvdb::math::Transform::Ptr transform = openvdb::math::Transform::createLinearTransform(cellSize_);
	transform->postTranslate(openvdb::Vec3d(cellSize_/2, cellSize_/2, cellSize_/2));
	cellGrid_.setTransform(transform);

	Parameters::parse(parameters, Parameters::kGridRangeMax(), rangeMax_);
	Parameters::parse(parameters, Parameters::kGridRayTracing(), rayTracing_);

	UDEBUG("rangeMax_   =%f", rangeMax_);
	UDEBUG("rayTracing_ =%s", rayTracing_ ? "true" : "false");
}

VDBMap::~VDBMap()
{}

void VDBMap::clear()
{
	cellGrid_.clear();
	GlobalMap::clear();
}

unsigned long VDBMap::getMemoryUsed() const
{
	return GlobalMap::getMemoryUsed() + static_cast<unsigned long>(cellGrid_.memUsage());
}

void VDBMap::assemble(const std::list<std::pair<int, Transform> > & newPoses)
{
	auto accessor = cellGrid_.getAccessor();
	const openvdb::math::Transform & transform = cellGrid_.transform();

	for(const auto & pose : newPoses)
	{
		std::map<int, LocalGrid>::const_iterator localGridIter = cache().find(pose.first);
		if(localGridIter == cache().end())
		{
			continue;
		}
		const LocalGrid & localGrid = localGridIter->second;

		UDEBUG("Adding %d to openvdb map (cellSize=%f)", pose.first, cellSize_);

		const Eigen::Affine3f t = pose.second.toEigen3f();
		const openvdb::Vec3s sensorOrigin(pose.second.x() + localGrid.viewPoint.x,
				pose.second.y() + localGrid.viewPoint.y,
				pose.second.z() + localGrid.viewPoint.z);

		const bool computeRays = rayTracing_ && localGrid.emptyCells.empty();

		for(int pass=0; pass<2; ++pass)
		{
			const cv::Mat & cloud = pass == 0 ? localGrid.groundCells : localGrid.obstacleCells;
			const OccupancyType type = pass == 0 ? kTypeGround : kTypeObstacle;
			LaserScan scan = LaserScan::backwardCompatibility(cloud);
			for(int i=0; i<cloud.cols; ++i)
			{
				const pcl::PointXYZRGB pt = pcl::transformPoint(util3d::laserScanToPointRGB(scan, i), t);
				const openvdb::Vec3s point(pt.x, pt.y, pt.z);
				const openvdb::Vec3s sensorToPoint = point - sensorOrigin;
				const float length = sensorToPoint.length();
				const bool clamped = rangeMax_ > 0.0f && length > rangeMax_;

				if(!clamped)
				{
					const openvdb::Coord key = transform.worldToIndexCellCentered(point);
					const int32_t cell = accessor.getValue(key);
					const int previousType = cell == kTypeUnknown ? kTypeUnknown : cell >> kCellTypeShift;
					if(type == kTypeObstacle || previousType != kTypeObstacle)
					{
						const int32_t color = previousType > kTypeEmpty ? cell & kCellColorMask :
								static_cast<int32_t>(pt.rgba & kCellColorMask);
						accessor.setValue(key, ((int32_t)type << kCellTypeShift) | color);
					}
				}

				if(computeRays && length > 0.0f)
				{
					const openvdb::Vec3d eye = sensorOrigin / cellSize_;
					const openvdb::Vec3d direction = sensorToPoint / length / cellSize_;
					const openvdb::math::Ray<double> ray(eye, direction, 0.0, clamped ? rangeMax_ : length);
					openvdb::math::DDA<openvdb::math::Ray<double>, 0> tracer(ray);
					do
					{
						if(!accessor.isValueOn(tracer.voxel()))
						{
							accessor.setValue(tracer.voxel(), kTypeEmpty);
						}
					} while(tracer.step());
				}
			}
		}

		if(!localGrid.emptyCells.empty())
		{
			LaserScan scan = LaserScan::backwardCompatibility(localGrid.emptyCells);
			for(int i=0; i<localGrid.emptyCells.cols; ++i)
			{
				const pcl::PointXYZ pt = pcl::transformPoint(util3d::laserScanToPoint(scan, i), t);
				const openvdb::Coord key = transform.worldToIndexCellCentered(openvdb::Vec3d(pt.x, pt.y, pt.z));
				if(!accessor.isValueOn(key))
				{
					accessor.setValue(key, kTypeEmpty);
				}
			}
		}

		addAssembledNode(pose.first, pose.second);
	}
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr VDBMap::createCloud(
		std::vector<int> * obstacleIndices,
		std::vector<int> * emptyIndices,
		std::vector<int> * groundIndices) const
{
	pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

	for(auto it = cellGrid_.cbeginValueOn(); it; ++it)
	{
		const int32_t cell = *it;
		const int type = cell >> kCellTypeShift;

		const openvdb::Vec3d worldSpacePoint = cellGrid_.indexToWorld(it.getCoord());
		pcl::PointXYZRGB point;
		point.x = worldSpacePoint.x();
		point.y = worldSpacePoint.y();
		point.z = worldSpacePoint.z();

		const uint32_t rgb = type == kTypeEmpty ? kCellColorMask : (cell & kCellColorMask);
		point.rgba = 0xFF000000u | rgb;

		if(type == kTypeEmpty)
		{
			if(emptyIndices)
			{
				emptyIndices->push_back(cloud->size());
			}
		}
		else if(type == kTypeGround)
		{
			if(groundIndices)
			{
				groundIndices->push_back(cloud->size());
			}
		}
		else if(type == kTypeObstacle)
		{
			if(obstacleIndices)
			{
				obstacleIndices->push_back(cloud->size());
			}
		}

		cloud->push_back(point);
	}

	return cloud;
}

} // namespace rtabmap
