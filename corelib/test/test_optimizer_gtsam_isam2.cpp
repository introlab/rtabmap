// Tests for OptimizerGTSAM with GTSAM/Incremental=true (iSAM2): links that
// disappear from the input between calls must be removed from iSAM2, and links
// that come back must be re-added, so that each incremental optimization gives
// the same result as a batch optimization of the same input.
//
// Rtabmap::process() relies on this when a loop closure is rejected by
// RGBD/OptimizeMaxError (the new link is dropped from the next input), and
// when graph repair (RGBD/OptimizeMaxErrorRepairRadius) does a trial
// optimization without an old loop closure, which is then removed from memory
// (repair succeeded) or kept while the new loop closure is rejected (repair
// failed). Before tracking every live factor, only the factors added by the
// previous call could be removed: the old link stayed in iSAM2 during the
// trial, and the trial forgot the new loop closure, which then leaked in iSAM2
// after its rejection.
//
// The graph is a 2x2 m square driven twice, with odometry drifting in yaw, so
// that loop closures move the poses. A "bad" loop closure has a 0.8 m offset.

#include <gtest/gtest.h>
#include <rtabmap/core/Optimizer.h>
#include <rtabmap/core/optimizer/OptimizerGTSAM.h>
#include <rtabmap/core/Statistics.h>
#include <rtabmap/core/Link.h>
#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/Transform.h>
#include <rtabmap/utilite/UConversion.h>
#include <cmath>
#include <memory>

using namespace rtabmap;

namespace {

const float kBadOffset = 0.8f; // m

// Ground truth: square of 2 m side, nodes every meter, turning left at corners.
// Nodes 9, 10, 11 are at the same places as 1, 2, 3 (second lap).
Transform truth(int id)
{
	static const float xyYaw[11][3] = {
		{0,0,0}, {1,0,0}, {2,0,90}, {2,1,90}, {2,2,180}, {1,2,180},
		{0,2,270}, {0,1,270}, {0,0,0}, {1,0,0}, {2,0,90}};
	const float * p = xyYaw[id-1];
	return Transform(p[0], p[1], 0, 0, 0, p[2]*float(M_PI)/180.0f);
}

cv::Mat information(double sigma)
{
	return cv::Mat::eye(6, 6, CV_64FC1) / (sigma*sigma);
}

// Odometry links 1->2->...->lastId with a 3 deg yaw drift per link, and the
// matching (drifted) initial poses.
void odometry(int lastId, std::map<int, Transform> & poses, std::multimap<int, Link> & links)
{
	const Transform drift(0, 0, 0, 0, 0, 3.0f*float(M_PI)/180.0f);
	poses.insert(std::make_pair(1, truth(1)));
	for(int id=2; id<=lastId; ++id)
	{
		const Transform t = truth(id-1).inverse() * truth(id) * drift;
		links.insert(std::make_pair(id-1, Link(id-1, id, Link::kNeighbor, t, information(0.1))));
		poses.insert(std::make_pair(id, poses.at(id-1) * t));
	}
}

// Loop closure from -> to (from being the newest node), exact or with an offset.
std::pair<int, Link> loopClosure(int from, int to, bool bad)
{
	Transform t = truth(from).inverse() * truth(to);
	if(bad)
	{
		t = Transform(kBadOffset, 0, 0, 0, 0, 0) * t;
	}
	return std::make_pair(from, Link(from, to, Link::kGlobalClosure, t, information(0.05)));
}

ParametersMap gtsamParameters(bool incremental)
{
	ParametersMap parameters;
	parameters.insert(ParametersPair(Parameters::kOptimizerStrategy(), uNumber2Str((int)Optimizer::kTypeGTSAM)));
	parameters.insert(ParametersPair(Parameters::kGTSAMIncremental(), uBool2Str(incremental)));
	parameters.insert(ParametersPair(Parameters::kOptimizerIterations(), "100"));
	return parameters;
}

class OptimizerGTSAMISAM2Test : public ::testing::Test
{
protected:
	void SetUp() override
	{
		if(!Optimizer::isAvailable(Optimizer::kTypeGTSAM))
		{
			GTEST_SKIP() << "GTSAM not built in";
		}
		isam2_.reset(Optimizer::create(gtsamParameters(true)));
		ASSERT_EQ(Optimizer::kTypeGTSAM, isam2_->type());
		ASSERT_TRUE(dynamic_cast<OptimizerGTSAM*>(isam2_.get())->isIncremental());
	}

	// One incremental call, as Rtabmap::process() does after adding node lastId:
	// odometry up to lastId plus the given loop closures.
	std::map<int, Transform> optimize(int lastId, const std::list<std::pair<int, Link> > & loopClosures)
	{
		std::map<int, Transform> poses;
		std::multimap<int, Link> links;
		makeGraph(lastId, loopClosures, poses, links);
		return isam2_->optimize(1, poses, links);
	}

	// Batch optimization of the same input, as reference.
	static std::map<int, Transform> batch(int lastId, const std::list<std::pair<int, Link> > & loopClosures)
	{
		std::map<int, Transform> poses;
		std::multimap<int, Link> links;
		makeGraph(lastId, loopClosures, poses, links);
		std::unique_ptr<Optimizer> optimizer(Optimizer::create(gtsamParameters(false)));
		return optimizer->optimize(1, poses, links);
	}

	static void makeGraph(int lastId, const std::list<std::pair<int, Link> > & loopClosures,
			std::map<int, Transform> & poses, std::multimap<int, Link> & links)
	{
		odometry(lastId, poses, links);
		links.insert(loopClosures.begin(), loopClosures.end());
	}

	static float maxDistance(const std::map<int, Transform> & a, const std::map<int, Transform> & b)
	{
		EXPECT_EQ(a.size(), b.size());
		float maxDist = 0.0f;
		for(const auto & kv : a)
		{
			if(b.find(kv.first) == b.end())
			{
				ADD_FAILURE() << "node " << kv.first << " missing";
				continue;
			}
			maxDist = std::max(maxDist, kv.second.getDistance(b.at(kv.first)));
		}
		return maxDist;
	}

	// iSAM2 result must match batch on the same input, which itself must
	// differ from the batch result of what iSAM2 would have if it kept the
	// wrong factors (otherwise the test could not detect them).
	void expectSameAsBatch(
			const std::map<int, Transform> & result,
			int lastId,
			const std::list<std::pair<int, Link> > & input,
			const std::list<std::pair<int, Link> > & withStaleFactors)
	{
		const std::map<int, Transform> expected = batch(lastId, input);
		ASSERT_FALSE(result.empty());
		ASSERT_FALSE(expected.empty());
		ASSERT_GT(maxDistance(expected, batch(lastId, withStaleFactors)), 0.1f) << "test graph cannot detect stale factors";
		EXPECT_LT(maxDistance(result, expected), 0.02f) << "iSAM2 result differs from batch on the same links";
	}

	// The factors tracked by the optimizer are those live in iSAM2: one per
	// link of the last input, plus the root prior.
	void expectFactorsConsistent(int lastId, const std::list<std::pair<int, Link> > & loopClosures)
	{
		const OptimizerGTSAM * gtsam = dynamic_cast<const OptimizerGTSAM*>(isam2_.get());
		EXPECT_EQ(gtsam->getTrackedFactorsCount(), gtsam->getISAM2LiveFactorsCount());
		EXPECT_EQ((std::size_t)(lastId-1 + loopClosures.size() + 1), gtsam->getISAM2LiveFactorsCount());
	}

	std::unique_ptr<Optimizer> isam2_;
};

}  // namespace

TEST_F(OptimizerGTSAMISAM2Test, RejectedLoopClosureIsRemoved)
{
	const auto good = loopClosure(9, 1, false);
	const auto bad = loopClosure(10, 2, true);

	ASSERT_FALSE(optimize(9, {good}).empty());
	expectFactorsConsistent(9, {good});
	ASSERT_FALSE(optimize(10, {good, bad}).empty());
	expectFactorsConsistent(10, {good, bad});

	// "bad" rejected by RGBD/OptimizeMaxError: not in the next input
	const std::map<int, Transform> result = optimize(11, {good});
	expectFactorsConsistent(11, {good});
	expectSameAsBatch(result, 11, {good}, {good, bad});
}

// Graph repair succeeded: the trial optimization without the old loop closure
// is accepted, the old loop closure is removed from memory.
TEST_F(OptimizerGTSAMISAM2Test, RepairRemovesOldLoopClosure)
{
	const auto oldBad = loopClosure(9, 1, true);
	const auto newGood = loopClosure(10, 2, false);

	ASSERT_FALSE(optimize(9, {oldBad}).empty());
	ASSERT_FALSE(optimize(10, {oldBad, newGood}).empty()); // error too high

	// Trial of repairGraph(): same node, without the old loop closure
	const std::map<int, Transform> trial = optimize(10, {newGood});
	expectFactorsConsistent(10, {newGood});
	expectSameAsBatch(trial, 10, {newGood}, {oldBad, newGood});

	// Next node: the old loop closure is gone from memory
	const std::map<int, Transform> next = optimize(11, {newGood});
	expectFactorsConsistent(11, {newGood});
	expectSameAsBatch(next, 11, {newGood}, {oldBad, newGood});
}

// Graph repair failed: the trial optimization without the old loop closure
// still has a high error, so the new loop closure is rejected and the old one
// is kept.
TEST_F(OptimizerGTSAMISAM2Test, FailedRepairRestoresOldLoopClosure)
{
	const auto oldGood = loopClosure(9, 1, false);
	const auto newBad = loopClosure(10, 2, true);

	ASSERT_FALSE(optimize(9, {oldGood}).empty());
	ASSERT_FALSE(optimize(10, {oldGood, newBad}).empty()); // error too high

	// Trial of repairGraph(): without the old loop closure, error still high
	const std::map<int, Transform> trial = optimize(10, {newBad});
	expectFactorsConsistent(10, {newBad});
	expectSameAsBatch(trial, 10, {newBad}, {oldGood, newBad});

	// Next node: the new loop closure was rejected, the old one is back
	const std::map<int, Transform> next = optimize(11, {oldGood});
	expectFactorsConsistent(11, {oldGood});
	expectSameAsBatch(next, 11, {oldGood}, {oldGood, newBad});

	// Same failure again on the next node (as when the same old link is
	// blamed several times in a row): nothing accumulates.
	const auto newBad2 = loopClosure(11, 3, true);
	ASSERT_FALSE(optimize(11, {oldGood, newBad2}).empty());
	ASSERT_FALSE(optimize(11, {newBad2}).empty());
	std::map<int, Transform> poses;
	std::multimap<int, Link> links;
	makeGraph(11, {oldGood}, poses, links);
	const std::map<int, Transform> afterSecondFailure = isam2_->optimize(1, poses, links);
	expectFactorsConsistent(11, {oldGood});
	expectSameAsBatch(afterSecondFailure, 11, {oldGood}, {oldGood, newBad, newBad2});
}

TEST(OptimizerGTSAMISAM2Statistics, FactorCountsHaveStatisticHandles)
{
	EXPECT_EQ("Loop/Optimization_factors/", Statistics::kLoopOptimization_factors());
	EXPECT_EQ("Loop/Optimization_internal_factors/", Statistics::kLoopOptimization_internal_factors());
	Statistics stats; // default data is initialized on first construction
	const std::map<std::string, float> & defaults = Statistics::defaultData();
	EXPECT_NE(defaults.end(), defaults.find(Statistics::kLoopOptimization_factors()));
	EXPECT_NE(defaults.end(), defaults.find(Statistics::kLoopOptimization_internal_factors()));
}
