/*
Copyright (c) 2010-2024, Mathieu Labbe - IntRoLab - Universite de Sherbrooke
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

#include <rtabmap/core/ColmapExporter.h>
#include <rtabmap/core/util3d.h>
#include <rtabmap/core/util3d_filtering.h>
#include <rtabmap/core/util3d_transforms.h>
#include <rtabmap/utilite/UConversion.h>
#include <rtabmap/utilite/UDirectory.h>
#include <rtabmap/utilite/ULogger.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cstdint>
#include <fstream>

namespace rtabmap {

namespace {

// Number of accumulated points above which the cloud is filtered, to limit memory usage
const size_t kMinPointsBeforeFiltering = 5000000;

const int kColmapPinholeModel = 1;

// COLMAP binary files are little-endian, like all platforms supported by RTAB-Map.
template<typename T>
void write(std::ofstream & file, const T & value)
{
	file.write(reinterpret_cast<const char *>(&value), sizeof(T));
}

bool closeFile(std::ofstream & file, const std::string & path)
{
	file.close();
	if(!file)
	{
		UERROR("Failed writing \"%s\"", path.c_str());
		return false;
	}
	return true;
}

bool createDirectory(const std::string & path)
{
	if(!UDirectory::exists(path) && !UDirectory::makeDir(path, true))
	{
		UERROR("Failed creating directory \"%s\"", path.c_str());
		return false;
	}
	return true;
}

} // namespace

ColmapExporter::ColmapExporter(
		const std::string & directory,
		float voxelSize,
		float maxDepth,
		int depthDecimation) :
	directory_(directory),
	voxelSize_(voxelSize),
	maxDepth_(maxDepth),
	depthDecimation_(depthDecimation),
	rectifyImages_(false),
	depthConfidenceThr_(0),
	cloud_(new pcl::PointCloud<pcl::PointXYZRGB>),
	nextVoxelFiltering_(kMinPointsBeforeFiltering),
	pointsSaved_(0)
{
	UASSERT(voxelSize_ >= 0.0f);
	UASSERT(maxDepth_ >= 0.0f);
	UASSERT(depthDecimation_ >= 1);
}

bool ColmapExporter::init()
{
	UINFO("Exporting to \"%s\" (voxel size=%fm, max depth=%fm, depth decimation=%d, depth confidence threshold=%d, rectify images=%s)",
			directory_.c_str(), voxelSize_, maxDepth_, depthDecimation_, (int)depthConfidenceThr_, rectifyImages_?"true":"false");
	return createDirectory(directory_ + "/images") &&
		   createDirectory(directory_ + "/sparse/0");
}

int ColmapExporter::addNode(int id, const SensorData & sensorData, const Transform & pose)
{
	UASSERT(!pose.isNull());

	SensorData data = sensorData; // shallow copy, to uncompress images without changing the input
	data.uncompressData();
	cv::Mat image = data.imageRaw();

	std::vector<CameraModel> models = data.cameraModels();
	for(size_t i=0; i<data.stereoCameraModels().size(); ++i)
	{
		models.push_back(data.stereoCameraModels()[i].left());
	}
	if(image.empty() || models.empty())
	{
		UWARN("Node %d: no %s, ignoring it.", id, image.empty()?"image":"calibration");
		return 0;
	}

	// Images of multi-camera nodes are saved side by side
	UASSERT_MSG(image.cols % models.size() == 0,
			uFormat("Node %d: image width (%d) is not a multiple of the number of cameras (%d)",
					id, image.cols, (int)models.size()).c_str());
	const int width = image.cols / (int)models.size();
	const int height = image.rows;
	for(size_t i=0; i<models.size(); ++i)
	{
		if((models[i].imageWidth() > 0 && models[i].imageWidth() != width) ||
		   (models[i].imageHeight() > 0 && models[i].imageHeight() != height))
		{
			UWARN("Node %d: image size (%dx%d) of camera %d doesn't match its calibration (%dx%d), ignoring the node.",
					id, width, height, (int)i, models[i].imageWidth(), models[i].imageHeight());
			return 0;
		}
	}

	if(rectifyImages_ && data.stereoCameraModels().empty())
	{
		image = image.clone();
	}

	int added = 0;
	for(size_t i=0; i<models.size(); ++i)
	{
		CameraModel & model = models[i];
		if(!model.isValidForProjection() || model.localTransform().isNull())
		{
			UWARN("Node %d: camera %d is not calibrated, ignoring its image.", id, (int)i);
			continue;
		}

		cv::Mat cameraImage = image.colRange(width*(int)i, width*((int)i+1));
		if(rectifyImages_ && data.stereoCameraModels().empty())
		{
			if(!model.isValidForRectification() || !model.initRectificationMap())
			{
				UWARN("Node %d: camera %d cannot be rectified, ignoring its image.", id, (int)i);
				continue;
			}
			// Write in the full image, which is also used below to color the 3D points
			model.rectifyImage(cameraImage).copyTo(cameraImage);
		}

		if(cameraImage.channels() == 1)
		{
			// Tools using COLMAP datasets generally expect color images
			cv::Mat color;
			cv::cvtColor(cameraImage, color, cv::COLOR_GRAY2BGR);
			cameraImage = color;
		}

		Image entry;
		entry.name = models.size() == 1 ? uFormat("%d.jpg", id) : uFormat("%d_%d.jpg", id, (int)i);
		const std::string path = directory_ + "/images/" + entry.name;
		bool written = false;
		try
		{
			written = cv::imwrite(path, cameraImage);
		}
		catch(const cv::Exception & e)
		{
			UERROR("%s", e.what());
		}
		if(!written)
		{
			UERROR("Failed saving \"%s\"", path.c_str());
			continue;
		}

		// The center of the top-left pixel is (0.5,0.5) in COLMAP, but (0,0) in OpenCV
		std::vector<double> camera(6);
		camera[0] = width;
		camera[1] = height;
		camera[2] = model.fx();
		camera[3] = model.fy();
		camera[4] = model.cx() + 0.5;
		camera[5] = model.cy() + 0.5;
		entry.cameraId = cameras_.insert(std::make_pair(camera, (int)cameras_.size()+1)).first->second;

		const Eigen::Affine3d worldToCamera = (pose * model.localTransform()).toEigen3d().inverse();
		entry.rotation = Eigen::Quaterniond(worldToCamera.linear()).normalized();
		entry.translation = worldToCamera.translation();
		images_.push_back(entry);
		++added;
	}

	if(added > 0 && !data.depthOrRightRaw().empty())
	{
		if(rectifyImages_ && data.stereoCameraModels().empty())
		{
			// Copies, as the images of data are cleared by setRGBDImage()
			const cv::Mat depth = data.depthRaw();
			const cv::Mat confidence = data.depthConfidenceRaw();
			const std::vector<CameraModel> cameraModels = data.cameraModels();
			data.setRGBDImage(image, depth, confidence, cameraModels);
		}
		pcl::IndicesPtr indices(new std::vector<int>);
		pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud = util3d::cloudRGBFromSensorData(
				data,
				depthDecimation_,
				maxDepth_,
				0.0f,
				indices.get(),
				stereoParameters_,
				std::vector<float>(),
				depthConfidenceThr_);
		UDEBUG("Node %d: %d images, %d 3D points", id, added, (int)indices->size());
		if(!indices->empty())
		{
			if(voxelSize_ > 0.0f)
			{
				cloud = util3d::voxelize(cloud, indices, voxelSize_);
			}
			else
			{
				cloud = util3d::removeNaNFromPointCloud(cloud);
			}
			*cloud_ += *util3d::transformPointCloud(cloud, pose);
		}
		if(voxelSize_ > 0.0f && cloud_->size() > nextVoxelFiltering_)
		{
			const size_t before = cloud_->size();
			cloud_ = util3d::voxelize(cloud_, voxelSize_);
			nextVoxelFiltering_ = std::max(kMinPointsBeforeFiltering, cloud_->size()*2);
			UDEBUG("Filtered accumulated 3D points from %d to %d", (int)before, (int)cloud_->size());
		}
	}
	return added;
}

bool ColmapExporter::save(int maxPoints)
{
	UASSERT(maxPoints >= 0);
	if(images_.empty())
	{
		UERROR("No calibrated images to export.");
		return false;
	}
	const std::string directory = directory_ + "/sparse/0/";
	return saveCameras(directory + "cameras.bin") &&
		   saveImages(directory + "images.bin") &&
		   savePoints(directory + "points3D.bin", maxPoints);
}

bool ColmapExporter::saveCameras(const std::string & path) const
{
	std::ofstream file(path.c_str(), std::ios::binary);
	write<uint64_t>(file, cameras_.size());
	for(std::map<std::vector<double>, int>::const_iterator iter=cameras_.begin(); iter!=cameras_.end(); ++iter)
	{
		const std::vector<double> & camera = iter->first;
		write<uint32_t>(file, iter->second);
		write<int32_t>(file, kColmapPinholeModel);
		write<uint64_t>(file, (uint64_t)camera[0]); // width
		write<uint64_t>(file, (uint64_t)camera[1]); // height
		for(size_t i=2; i<camera.size(); ++i)       // fx, fy, cx, cy
		{
			write<double>(file, camera[i]);
		}
	}
	return closeFile(file, path);
}

bool ColmapExporter::saveImages(const std::string & path) const
{
	std::ofstream file(path.c_str(), std::ios::binary);
	write<uint64_t>(file, images_.size());
	for(size_t i=0; i<images_.size(); ++i)
	{
		const Image & image = images_[i];
		write<uint32_t>(file, (uint32_t)i+1);
		write<double>(file, image.rotation.w());
		write<double>(file, image.rotation.x());
		write<double>(file, image.rotation.y());
		write<double>(file, image.rotation.z());
		write<double>(file, image.translation.x());
		write<double>(file, image.translation.y());
		write<double>(file, image.translation.z());
		write<uint32_t>(file, image.cameraId);
		file.write(image.name.c_str(), image.name.size()+1); // null-terminated
		write<uint64_t>(file, 0); // number of 2D points
	}
	return closeFile(file, path);
}

bool ColmapExporter::savePoints(const std::string & path, int maxPoints)
{
	if(voxelSize_ > 0.0f && !cloud_->empty())
	{
		cloud_ = util3d::voxelize(cloud_, voxelSize_);
	}
	const size_t total = cloud_->size();
	const size_t count = maxPoints > 0 ? std::min(total, (size_t)maxPoints) : total;

	std::ofstream file(path.c_str(), std::ios::binary);
	write<uint64_t>(file, count);
	for(size_t i=0; i<count; ++i)
	{
		const pcl::PointXYZRGB & pt = cloud_->at((size_t)((uint64_t)i * total / count)); // evenly distributed
		write<uint64_t>(file, i+1);
		write<double>(file, pt.x);
		write<double>(file, pt.y);
		write<double>(file, pt.z);
		write<uint8_t>(file, pt.r);
		write<uint8_t>(file, pt.g);
		write<uint8_t>(file, pt.b);
		write<double>(file, 0.0); // reprojection error
		write<uint64_t>(file, 0); // track length
	}
	pointsSaved_ = (int)count;
	UINFO("Exported %d images, %d cameras and %d 3D points (%d before limiting to maximum %d)",
			(int)images_.size(), (int)cameras_.size(), pointsSaved_, (int)total, maxPoints);
	return closeFile(file, path);
}

} // namespace rtabmap
