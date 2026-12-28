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

#ifndef CORELIB_INCLUDE_RTABMAP_CORE_COLMAPEXPORTER_H_
#define CORELIB_INCLUDE_RTABMAP_CORE_COLMAPEXPORTER_H_

#include "rtabmap/core/rtabmap_core_export.h" // DLL export/import defines

#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/SensorData.h>
#include <rtabmap/core/Transform.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <Eigen/Geometry>
#include <map>
#include <string>
#include <vector>

namespace rtabmap {

/**
 * @brief Exports a map as a COLMAP sparse model with images, e.g., to train 3D Gaussian Splatting.
 *
 * The following files are written:
 * @code
 * <directory>/images/<node id>.jpg       (or <node id>_<camera index>.jpg for multi-camera nodes)
 * <directory>/sparse/0/cameras.bin       (PINHOLE models)
 * <directory>/sparse/0/images.bin
 * <directory>/sparse/0/points3D.bin
 * @endcode
 *
 * The world frame is the map frame, in meters. 3D points are created from the depth or stereo
 * images. They don't have tracks, thus the model can initialize tools using known camera poses,
 * but it cannot be used for bundle adjustment in COLMAP.
 *
 * Images are written as nodes are added, so that only one node needs to be loaded at a time:
 * @code
 * ColmapExporter exporter("/path/to/output");
 * if(exporter.init())
 * {
 *     for(...)
 *     {
 *         exporter.addNode(id, data, pose);
 *     }
 *     exporter.save();
 * }
 * @endcode
 *
 * @see https://colmap.github.io/format.html
 */
class RTABMAP_CORE_EXPORT ColmapExporter
{
public:
	/**
	 * @param directory Output directory, created by init() if it doesn't exist.
	 * @param voxelSize Voxel size (m) used to filter the 3D points, 0 to keep all of them.
	 * @param maxDepth Maximum depth (m) of the 3D points, 0 for no limit.
	 * @param depthDecimation Decimation of the depth image before creating the 3D points.
	 */
	ColmapExporter(
			const std::string & directory,
			float voxelSize = 0.02f,
			float maxDepth = 5.0f,
			int depthDecimation = 1);

	/**
	 * @brief Sets if images should be rectified before being saved (default false).
	 *
	 * RTAB-Map normally saves rectified images. That is not the case for RGB-D images when
	 * `Rtabmap/ImagesAlreadyRectified` is false and `Rtabmap/RectifyOnlyFeatures` is true.
	 */
	void setImagesRectificationEnabled(bool enabled) {rectifyImages_ = enabled;}

	/**
	 * @brief Sets the parameters used to compute the disparity of stereo images
	 * (`Stereo/`, `StereoBM/` and `StereoSGBM/` groups). Default parameters are used if not set.
	 */
	void setStereoParameters(const ParametersMap & parameters) {stereoParameters_ = parameters;}

	/**
	 * @brief Sets the minimum confidence (0=low, 100=high) of the depth values used to create the 3D points.
	 * Ignored if there is no depth confidence in the data (default 0, all depth values are used).
	 */
	void setDepthConfidenceThreshold(unsigned char threshold) {depthConfidenceThr_ = threshold;}

	/**
	 * @brief Creates the output directories.
	 * @return false if they cannot be created.
	 */
	bool init();

	/**
	 * @brief Saves the images of a node and accumulates its 3D points.
	 * @param id Node id, used as image name.
	 * @param data Sensor data with images (compressed or not) and calibration.
	 * @param pose Pose of the node (base frame) in map frame.
	 * @return Number of images saved, 0 if the node has no image or no valid calibration (a warning is logged).
	 */
	int addNode(int id, const SensorData & data, const Transform & pose);

	/**
	 * @brief Writes the sparse model. To call after all nodes have been added.
	 * @param maxPoints Maximum number of 3D points saved, 0 for no limit.
	 * @return false if there are no images or if a file cannot be written.
	 */
	bool save(int maxPoints = 0);

	/// Returns the number of images saved.
	int imagesSaved() const {return (int)images_.size();}
	/// Returns the number of 3D points written by save().
	int pointsSaved() const {return pointsSaved_;}

private:
	struct Image
	{
		std::string name;
		int cameraId;
		Eigen::Quaterniond rotation;  // world to camera (optical frame)
		Eigen::Vector3d translation;
	};

	bool saveCameras(const std::string & path) const;
	bool saveImages(const std::string & path) const;
	bool savePoints(const std::string & path, int maxPoints);

private:
	std::string directory_;
	float voxelSize_;
	float maxDepth_;
	int depthDecimation_;
	bool rectifyImages_;
	ParametersMap stereoParameters_;
	unsigned char depthConfidenceThr_;
	std::map<std::vector<double>, int> cameras_; // <[width height fx fy cx cy], camera id>
	std::vector<Image> images_;
	pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_;
	size_t nextVoxelFiltering_;
	int pointsSaved_;
};

} // namespace rtabmap

#endif /* CORELIB_INCLUDE_RTABMAP_CORE_COLMAPEXPORTER_H_ */
