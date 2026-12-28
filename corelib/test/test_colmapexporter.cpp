/*
Copyright (c) 2010-2026, Mathieu Labbe - IntRoLab - Universite de Sherbrooke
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

#include "gtest/gtest.h"

#include "TestUtils.h"

#include <rtabmap/core/ColmapExporter.h>
#include <rtabmap/core/Compression.h>
#include <rtabmap/utilite/UDirectory.h>
#include <rtabmap/utilite/UFile.h>
#include <rtabmap/utilite/UStl.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdint>
#include <fstream>

using namespace rtabmap;

namespace {

template<typename T>
T read(std::ifstream & file)
{
	T value = T();
	file.read(reinterpret_cast<char *>(&value), sizeof(T));
	EXPECT_TRUE(file.good());
	return value;
}

struct ColmapCamera {uint64_t width; uint64_t height; double fx; double fy; double cx; double cy;};
struct ColmapImage {std::string name; uint32_t cameraId; Eigen::Quaterniond q; Eigen::Vector3d t;};
struct ColmapPoint {Eigen::Vector3d xyz; cv::Vec3b rgb;};

struct ColmapModel
{
	std::map<uint32_t, ColmapCamera> cameras;
	std::vector<ColmapImage> images;
	std::vector<ColmapPoint> points;
};

void expectEndOfFile(std::ifstream & file)
{
	EXPECT_EQ(file.peek(), std::ifstream::traits_type::eof());
}

// Independent reader, following https://colmap.github.io/format.html
ColmapModel readModel(const std::string & directory)
{
	ColmapModel model;
	std::ifstream cameras((directory+"/sparse/0/cameras.bin").c_str(), std::ios::binary);
	for(uint64_t i=0, n=read<uint64_t>(cameras); i<n && cameras.good(); ++i)
	{
		uint32_t id = read<uint32_t>(cameras);
		EXPECT_EQ(read<int32_t>(cameras), 1); // PINHOLE
		ColmapCamera & c = model.cameras[id];
		c.width = read<uint64_t>(cameras);
		c.height = read<uint64_t>(cameras);
		c.fx = read<double>(cameras);
		c.fy = read<double>(cameras);
		c.cx = read<double>(cameras);
		c.cy = read<double>(cameras);
	}
	expectEndOfFile(cameras);

	std::ifstream images((directory+"/sparse/0/images.bin").c_str(), std::ios::binary);
	for(uint64_t i=0, n=read<uint64_t>(images); i<n && images.good(); ++i)
	{
		ColmapImage image;
		EXPECT_EQ(read<uint32_t>(images), i+1);
		image.q.w() = read<double>(images);
		image.q.x() = read<double>(images);
		image.q.y() = read<double>(images);
		image.q.z() = read<double>(images);
		for(int j=0; j<3; ++j)
		{
			image.t[j] = read<double>(images);
		}
		image.cameraId = read<uint32_t>(images);
		std::getline(images, image.name, '\0');
		EXPECT_EQ(read<uint64_t>(images), 0u);
		model.images.push_back(image);
	}
	expectEndOfFile(images);

	std::ifstream points((directory+"/sparse/0/points3D.bin").c_str(), std::ios::binary);
	for(uint64_t i=0, n=read<uint64_t>(points); i<n && points.good(); ++i)
	{
		ColmapPoint point;
		read<uint64_t>(points); // id
		for(int j=0; j<3; ++j)
		{
			point.xyz[j] = read<double>(points);
		}
		for(int j=0; j<3; ++j)
		{
			point.rgb[j] = read<uint8_t>(points);
		}
		read<double>(points); // error
		EXPECT_EQ(read<uint64_t>(points), 0u); // track length
		model.points.push_back(point);
	}
	expectEndOfFile(points);
	return model;
}

class ColmapExporterTest : public ::testing::Test
{
protected:
	ColmapExporterTest() :
		directory_(test::tempPath("rtabmap_colmap_test_" + std::to_string(test::getPid()))) {}
	virtual void SetUp() {removeAll();}
	virtual void TearDown() {removeAll();}

	void removeAll()
	{
		const std::string directories[] = {"/images", "/sparse/0", "/sparse", ""};
		for(const std::string & name : directories)
		{
			const std::string path = directory_ + name;
			if(UDirectory::exists(path))
			{
				const std::list<std::string> files = UDirectory(path).getFileNames();
				for(const std::string & file : files)
				{
					UFile::erase(path + "/" + file);
				}
				UDirectory::removeDir(path);
			}
		}
	}

	std::string directory_;
};

// Left half in red, right half in green (BGR), with a different depth for each of them
cv::Mat testImage()
{
	cv::Mat image(48, 64, CV_8UC3, cv::Scalar(0,0,255));
	image.colRange(32, 64).setTo(cv::Scalar(0,255,0));
	return image;
}
cv::Mat testDepth()
{
	cv::Mat depth(48, 64, CV_16UC1, cv::Scalar(1000));
	depth.colRange(32, 64).setTo(cv::Scalar(2000));
	return depth;
}
CameraModel testModel(const Transform & localTransform = CameraModel::opticalRotation(), double fx = 50.0)
{
	return CameraModel(fx, 55.0, 30.0, 25.0, localTransform, 0.0, cv::Size(64, 48));
}

} // namespace

// Projecting the exported points in the exported camera must give back the color of the image.
// It fails if the poses are not world to camera, not in optical frame or if the quaternion is not wxyz.
TEST_F(ColmapExporterTest, PointsReprojectInImages)
{
	const Transform localTransform = Transform(0.1f, -0.2f, 0.3f, 0.0f, 0.2f, 0.0f) * CameraModel::opticalRotation();
	SensorData data(testImage(), testDepth(), testModel(localTransform), 1);

	ColmapExporter exporter(directory_, 0.0f, 0.0f, 1);
	ASSERT_TRUE(exporter.init());
	EXPECT_EQ(exporter.addNode(7, data, Transform(1.0f, 2.0f, 3.0f, 0.3f, -0.4f, 1.5f)), 1);
	ASSERT_TRUE(exporter.save());
	EXPECT_EQ(exporter.imagesSaved(), 1);
	EXPECT_EQ(exporter.pointsSaved(), 48*64);

	const ColmapModel model = readModel(directory_);
	ASSERT_EQ(model.images.size(), 1u);
	EXPECT_EQ(model.images[0].name, "7.jpg");
	ASSERT_EQ(model.cameras.count(model.images[0].cameraId), 1u);
	const ColmapCamera & camera = model.cameras.at(model.images[0].cameraId);
	EXPECT_EQ(camera.width, 64u);
	EXPECT_EQ(camera.height, 48u);
	EXPECT_DOUBLE_EQ(camera.fx, 50.0);
	EXPECT_DOUBLE_EQ(camera.fy, 55.0);
	EXPECT_DOUBLE_EQ(camera.cx, 30.5); // half pixel offset between OpenCV and COLMAP
	EXPECT_DOUBLE_EQ(camera.cy, 25.5);
	EXPECT_NEAR(model.images[0].q.norm(), 1.0, 1e-9);

	ASSERT_EQ(model.points.size(), 48u*64u);
	for(const ColmapPoint & point : model.points)
	{
		const Eigen::Vector3d pt = model.images[0].q * point.xyz + model.images[0].t;
		const double u = pt.x()/pt.z()*camera.fx + camera.cx;
		const double v = pt.y()/pt.z()*camera.fy + camera.cy;
		ASSERT_GT(u, 0.0);
		ASSERT_LT(u, 64.0);
		ASSERT_GT(v, 0.0);
		ASSERT_LT(v, 48.0);
		const bool left = u < 32.0;
		ASSERT_NEAR(pt.z(), left ? 1.0 : 2.0, 1e-3);
		ASSERT_EQ(point.rgb, left ? cv::Vec3b(255,0,0) : cv::Vec3b(0,255,0));
	}
}

TEST_F(ColmapExporterTest, MultiCameraImagesAreSplit)
{
	cv::Mat image, depth;
	cv::hconcat(cv::Mat(48, 64, CV_8UC3, cv::Scalar::all(50)), cv::Mat(48, 64, CV_8UC3, cv::Scalar::all(200)), image);
	cv::hconcat(testDepth(), testDepth(), depth);
	std::vector<CameraModel> models;
	models.push_back(testModel());
	models.push_back(testModel(Transform(0,0,0,0,0,(float)CV_PI/2.0f)*CameraModel::opticalRotation(), 60.0));

	ColmapExporter exporter(directory_);
	ASSERT_TRUE(exporter.init());
	EXPECT_EQ(exporter.addNode(1, SensorData(image, depth, models, 1), Transform::getIdentity()), 2);
	EXPECT_EQ(exporter.addNode(2, SensorData(image, depth, models, 2), Transform(1,0,0,0,0,0)), 2);
	ASSERT_TRUE(exporter.save());

	const ColmapModel model = readModel(directory_);
	EXPECT_EQ(model.cameras.size(), 2u); // shared between nodes
	ASSERT_EQ(model.images.size(), 4u);
	EXPECT_EQ(model.images[1].name, "1_1.jpg");
	EXPECT_DOUBLE_EQ(model.cameras.at(model.images[1].cameraId).fx, 60.0);
	EXPECT_EQ(model.images[1].cameraId, model.images[3].cameraId);
	for(int i=0; i<2; ++i)
	{
		cv::Mat saved = cv::imread(directory_ + "/images/" + model.images[i].name);
		ASSERT_EQ(saved.size(), cv::Size(64, 48));
		EXPECT_NEAR(cv::mean(saved)[0], i==0 ? 50.0 : 200.0, 2.0);
	}
}

// Images are saved rectified in databases while the calibration still contains the distortion:
// images should not be rectified twice, and the rectified intrinsics should be used.
TEST_F(ColmapExporterTest, RectifiesOnlyWhenEnabled)
{
	cv::Mat K = cv::Mat_<double>({3,3}, {50,0,32, 0,50,24, 0,0,1});
	cv::Mat D = cv::Mat_<double>({1,5}, {-0.3,0.05,0,0,0});
	cv::Mat P = cv::Mat_<double>({3,4}, {40,0,31,0, 0,41,23,0, 0,0,1,0});
	CameraModel camera("test", cv::Size(64,48), K, D, cv::Mat::eye(3,3,CV_64FC1), P);
	SensorData data(testImage(), testDepth(), camera, 1);
	CameraModel rectified = camera;
	ASSERT_TRUE(rectified.initRectificationMap());

	for(int enabled=0; enabled<2; ++enabled)
	{
		removeAll();
		ColmapExporter exporter(directory_);
		exporter.setImagesRectificationEnabled(enabled == 1);
		ASSERT_TRUE(exporter.init());
		ASSERT_EQ(exporter.addNode(1, data, Transform::getIdentity()), 1);
		ASSERT_TRUE(exporter.save());

		const ColmapModel model = readModel(directory_);
		ASSERT_EQ(model.cameras.size(), 1u);
		EXPECT_DOUBLE_EQ(model.cameras.begin()->second.fx, 40.0);
		EXPECT_DOUBLE_EQ(model.cameras.begin()->second.cx, 31.5);
		cv::Mat expected = enabled ? rectified.rectifyImage(testImage()) : testImage();
		cv::Mat other = enabled ? testImage() : rectified.rectifyImage(testImage());
		cv::Mat saved = cv::imread(directory_ + "/images/1.jpg");
		ASSERT_EQ(saved.size(), expected.size());
		EXPECT_LT(cv::norm(saved, expected, cv::NORM_L1), 0.5*cv::norm(saved, other, cv::NORM_L1));
	}
	EXPECT_EQ(cv::norm(data.imageRaw(), testImage(), cv::NORM_INF), 0.0); // input not modified
}

TEST_F(ColmapExporterTest, CompressedDataAndPointFilters)
{
	SensorData data;
	data.setRGBDImage(compressImage2(testImage(), ".png"), compressImage2(testDepth(), ".png"), testModel());

	ColmapExporter exporter(directory_, 0.0f, 1.5f, 1);
	ASSERT_TRUE(exporter.init());
	ASSERT_EQ(exporter.addNode(1, data, Transform::getIdentity()), 1);
	ASSERT_TRUE(exporter.save());
	EXPECT_EQ(readModel(directory_).points.size(), 48u*32u); // right side over maximum depth
	ASSERT_TRUE(exporter.save(100));
	EXPECT_EQ(exporter.pointsSaved(), 100);
	EXPECT_EQ(readModel(directory_).points.size(), 100u);
}

TEST_F(ColmapExporterTest, NodesWithoutDepthOrCalibration)
{
	ColmapExporter exporter(directory_);
	ASSERT_TRUE(exporter.init());
	EXPECT_EQ(exporter.addNode(1, SensorData(), Transform::getIdentity()), 0);
	EXPECT_EQ(exporter.addNode(2, SensorData(testImage(), 2), Transform::getIdentity()), 0);
	EXPECT_FALSE(exporter.save()); // no images

	EXPECT_EQ(exporter.addNode(3, SensorData(testImage(), testModel(), 3), Transform::getIdentity()), 1);
	EXPECT_TRUE(exporter.save());
	const ColmapModel model = readModel(directory_);
	EXPECT_EQ(model.images.size(), 1u);
	EXPECT_TRUE(model.points.empty());
}

// The texture of the right image is shifted by 8 pixels, thus all points are at 50*0.4/8 = 2.5 m.
TEST_F(ColmapExporterTest, GrayscaleStereoWithParameters)
{
	cv::Mat texture(240, 330, CV_8UC1);
	cv::RNG rng(1);
	rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
	cv::GaussianBlur(texture, texture, cv::Size(5,5), 0);
	cv::normalize(texture, texture, 0, 255, cv::NORM_MINMAX);
	const cv::Mat left = texture.colRange(0, 320).clone();
	const cv::Mat right = texture.colRange(8, 328).clone();
	const StereoCameraModel model(50.0, 50.0, 160.0, 120.0, 0.4, CameraModel::opticalRotation(), cv::Size(320, 240));
	const SensorData data(left, right, model, 1);

	ParametersMap parameters;
	parameters.insert(ParametersPair(Parameters::kStereoBMNumDisparities(), "32"));
	int points[2] = {0, 0};
	for(int i=0; i<2; ++i)
	{
		removeAll();
		// Second time: the disparity of the points is outside the search range
		uInsert(parameters, ParametersPair(Parameters::kStereoBMMinDisparity(), i==0 ? "0" : "16"));
		ColmapExporter exporter(directory_, 0.0f, 0.0f, 1);
		exporter.setStereoParameters(parameters);
		ASSERT_TRUE(exporter.init());
		ASSERT_EQ(exporter.addNode(1, data, Transform::getIdentity()), 1);
		ASSERT_TRUE(exporter.save());
		for(const ColmapPoint & point : readModel(directory_).points)
		{
			points[i] += std::abs(point.xyz.x() - 2.5) < 0.1 ? 1 : 0; // x is forward in map frame
		}

		const cv::Mat saved = cv::imread(directory_ + "/images/1.jpg", cv::IMREAD_UNCHANGED);
		ASSERT_EQ(saved.type(), CV_8UC3);
		cv::Mat gray;
		cv::cvtColor(saved, gray, cv::COLOR_BGR2GRAY);
		EXPECT_LT(cv::norm(gray, left, cv::NORM_L1)/left.total(), 5.0);
	}
	EXPECT_GT(points[0], 10000);
	EXPECT_LT(points[1], points[0]/10);
}

TEST_F(ColmapExporterTest, DepthConfidence)
{
	cv::Mat K = cv::Mat_<double>({3,3}, {50,0,32, 0,50,24, 0,0,1});
	cv::Mat P = cv::Mat_<double>({3,4}, {50,0,32,0, 0,50,24,0, 0,0,1,0});
	const CameraModel camera("test", cv::Size(64,48), K, cv::Mat::zeros(1,5,CV_64FC1), cv::Mat::eye(3,3,CV_64FC1), P);
	cv::Mat confidence(48, 64, CV_8UC1, cv::Scalar(100));
	confidence.colRange(32, 64).setTo(cv::Scalar(10));
	SensorData data;
	data.setRGBDImage(testImage(), testDepth(), confidence, camera);

	// The confidence should also be used when images are rectified
	for(int rectify=0; rectify<2; ++rectify)
	{
		for(int threshold=0; threshold<=50; threshold+=50)
		{
			removeAll();
			ColmapExporter exporter(directory_, 0.0f, 0.0f, 1);
			exporter.setImagesRectificationEnabled(rectify == 1);
			exporter.setDepthConfidenceThreshold(threshold);
			ASSERT_TRUE(exporter.init());
			ASSERT_EQ(exporter.addNode(1, data, Transform::getIdentity()), 1);
			ASSERT_TRUE(exporter.save());
			EXPECT_EQ(exporter.pointsSaved(), threshold == 0 ? 48*64 : 48*32) << "rectify=" << rectify;
		}
	}
}

TEST_F(ColmapExporterTest, ImageSizeDifferentThanCalibration)
{
	cv::Mat image, depth;
	cv::resize(testImage(), image, cv::Size(32, 24));
	cv::resize(testDepth(), depth, cv::Size(32, 24), 0, 0, cv::INTER_NEAREST);
	SensorData data;
	data.setRGBDImage(image, depth, testModel()); // calibration is 64x48

	ColmapExporter exporter(directory_);
	ASSERT_TRUE(exporter.init());
	EXPECT_EQ(exporter.addNode(1, data, Transform::getIdentity()), 0);
	EXPECT_EQ(exporter.imagesSaved(), 0);
	EXPECT_TRUE(UDirectory(directory_+"/images").getFileNames().empty());
}
