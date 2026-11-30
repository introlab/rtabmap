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

// LoopClosureLocalSearch (private header in corelib/src) with a hand-made
// graph: the registration is simulated with the ground truth poses.

#include <gtest/gtest.h>
#include "LoopClosureLocalSearch.h"
#include <rtabmap/core/Optimizer.h>
#include <rtabmap/core/ProgressState.h>
#include <rtabmap/core/RegistrationInfo.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/utilite/UConversion.h>
#include <rtabmap/utilite/UStl.h>
#include <rtabmap/utilite/UMutex.h>
#include <memory>
#include <set>
#include <vector>

using namespace rtabmap;

namespace {

// Out and back along x: nodes 1..5 at x=0..4, then 6..9 back at x=3..0 (same
// places as 4..1). Odometry drifts by "drift" m on y at each step back.
struct Scenario
{
	std::map<int, Transform> groundTruth;
	std::map<int, Transform> poses;
	std::multimap<int, Link> links;
	std::map<int, int> mapIds;
};

Scenario makeScenario(int returnMapId = 1, float drift = 0.1f, double odometryInformation = 100.0)
{
	Scenario s;
	const float xs[9] = {0, 1, 2, 3, 4, 3, 2, 1, 0};
	for(int i=0; i<9; ++i)
	{
		int id = i+1;
		s.groundTruth.insert(std::make_pair(id, Transform(xs[i], 0, 0, 0, 0, 0)));
		s.poses.insert(std::make_pair(id, Transform(xs[i], i>4?drift*(i-4):0.0f, 0, 0, 0, 0)));
		s.mapIds.insert(std::make_pair(id, i<5?1:returnMapId));
		if(id > 1)
		{
			s.links.insert(std::make_pair(id-1, Link(id-1, id, Link::kNeighbor,
					s.poses.at(id-1).inverse() * s.poses.at(id),
					cv::Mat::eye(6, 6, CV_64FC1) * odometryInformation)));
		}
	}
	return s;
}

const std::set<std::pair<int, int> > kExpected = {{1,9}, {2,8}, {3,7}, {4,6}};

ParametersMap searchParameters(int optimizerType)
{
	ParametersMap params;
	params[Parameters::kOptimizerStrategy()] = uNumber2Str(optimizerType);
	params[Parameters::kRGBDOptimizeMaxError()] = "3";
	// The nodes have no features: the registration below doesn't need them
	params[Parameters::kRGBDLoopClosureReextractFeatures()] = "true";
	return params;
}

std::vector<int> availableOptimizers()
{
	std::vector<int> types;
	for(int type : {Optimizer::kTypeG2O, Optimizer::kTypeGTSAM, Optimizer::kTypeCeres})
	{
		if(Optimizer::isAvailable((Optimizer::Type)type))
		{
			types.push_back(type);
		}
	}
	return types;
}

// Candidate options, with the threads and the iterations of the search
struct SearchOptions : public LoopClosureLocalSearch::CandidateOptions
{
	int threads = 1;
	int iterations = 1;
};

// Run the search on the scenario. The registration succeeds only for nodes at
// the same place (ground truth), unless "registration" is set.
struct Result
{
	int returned = 0;
	bool canceled = false;
	std::list<Link> loopClosures;
	std::map<int, Transform> optimizedPoses;
	std::set<std::pair<int, int> > registered;

	std::set<std::pair<int, int> > pairs() const
	{
		std::set<std::pair<int, int> > out;
		for(const Link & link : loopClosures)
		{
			out.insert(std::make_pair(std::min(link.from(), link.to()), std::max(link.from(), link.to())));
		}
		return out;
	}
};

Result search(
		const Scenario & s,
		int optimizerType,
		const SearchOptions & options,
		const LoopClosureLocalSearch::CustomCandidateFilterCallback & filter = LoopClosureLocalSearch::CustomCandidateFilterCallback(),
		const ProgressState * state = 0,
		const std::map<std::pair<int, int>, Transform> & wrongRegistrations = std::map<std::pair<int, int>, Transform>())
{
	ParametersMap params = searchParameters(optimizerType);
	Result result;
	UMutex mutex;
	LoopClosureLocalSearch search(
			params,
			options,
			[&s](int id, bool, bool) {
				return Signature(id, s.mapIds.at(id), 0);
			},
			[&](Signature & from, Signature & to, const Transform &, RegistrationInfo * info) {
				{
					UScopeMutex lock(mutex);
					result.registered.insert(std::make_pair(from.id(), to.id()));
				}
				std::map<std::pair<int, int>, Transform>::const_iterator iter = wrongRegistrations.find(std::make_pair(from.id(), to.id()));
				if(iter != wrongRegistrations.end())
				{
					info->covariance = cv::Mat::eye(6, 6, CV_64FC1) * 0.0001;
					return iter->second;
				}
				Transform t = s.groundTruth.at(from.id()).inverse() * s.groundTruth.at(to.id());
				if(t.getNorm() > 0.1f)
				{
					return Transform();
				}
				info->covariance = cv::Mat::eye(6, 6, CV_64FC1) * 0.0001;
				return t;
			},
			options.threads);
	if(filter)
	{
		search.setCustomCandidateFilterCallback(filter, "test filter");
	}
	result.returned = search.detect(s.poses, s.links, s.mapIds, options.iterations, state, result.loopClosures, result.optimizedPoses);
	result.canceled = search.canceled();
	return result;
}

SearchOptions defaultOptions(int threads = 1)
{
	SearchOptions options;
	options.clusterRadiusMax = 1.0f;
	options.clusterAngle = M_PI/6.0f;
	options.threads = threads;
	return options;
}

// Cancel at the first progress message
class CancelState : public ProgressState
{
public:
	bool callback(const std::string &) const override {return false;}
};

} // namespace

TEST(LoopClosureLocalSearchTest, FindsTheLoopClosuresOfTheGroundTruth)
{
	const Scenario s = makeScenario();
	for(int optimizer : availableOptimizers())
	{
		for(int threads : {1, 4})
		{
			SCOPED_TRACE(uFormat("optimizer=%d threads=%d", optimizer, threads));
			Result r = search(s, optimizer, defaultOptions(threads));
			EXPECT_EQ(4, r.returned);
			EXPECT_EQ(kExpected, r.pairs());
			for(const Link & link : r.loopClosures)
			{
				EXPECT_EQ(Link::kUserClosure, link.type());
			}
			// The drift is corrected: the last node is back at the start
			ASSERT_TRUE(uContains(r.optimizedPoses, 9));
			EXPECT_LT(r.optimizedPoses.at(9).getDistance(r.optimizedPoses.at(1)), 0.05f);
		}
	}
}

TEST(LoopClosureLocalSearchTest, IntraAndInterSessionOptions)
{
	const Scenario s = makeScenario(2); // back in another session
	for(int optimizer : availableOptimizers())
	{
		SCOPED_TRACE(uFormat("optimizer=%d", optimizer));
		SearchOptions options = defaultOptions();
		options.interSession = false;
		Result r = search(s, optimizer, options);
		EXPECT_EQ(0, r.returned);
		EXPECT_TRUE(r.registered.empty());

		options.interSession = true;
		options.intraSession = false;
		r = search(s, optimizer, options);
		EXPECT_EQ(kExpected, r.pairs());
	}
}

TEST(LoopClosureLocalSearchTest, NodeIdRangeOption)
{
	const Scenario s = makeScenario();
	for(int optimizer : availableOptimizers())
	{
		SCOPED_TRACE(uFormat("optimizer=%d", optimizer));
		SearchOptions options = defaultOptions();
		options.fromNodeId = 3;
		options.toNodeId = 3;
		Result r = search(s, optimizer, options);
		EXPECT_EQ((std::set<std::pair<int, int> >{{3,7}}), r.pairs());
	}
}

TEST(LoopClosureLocalSearchTest, CandidatesRejectedByTheFilterAreNotRegistered)
{
	const Scenario s = makeScenario();
	for(int optimizer : availableOptimizers())
	{
		SCOPED_TRACE(uFormat("optimizer=%d", optimizer));
		Result r = search(s, optimizer, defaultOptions(), [](int from, int to) {
			return !(std::min(from, to) == 1 && std::max(from, to) == 9);
		});
		EXPECT_EQ((std::set<std::pair<int, int> >{{2,8}, {3,7}, {4,6}}), r.pairs());
		EXPECT_EQ(0u, r.registered.count(std::make_pair(1, 9)));
		EXPECT_EQ(1u, r.registered.count(std::make_pair(2, 8)));
	}
}

TEST(LoopClosureLocalSearchTest, RejectsWrongRegistrations)
{
	// (2,8) registered 1 m off: it doesn't agree with (1,9) and odometry
	const Scenario s = makeScenario();
	std::map<std::pair<int, int>, Transform> wrong;
	wrong.insert(std::make_pair(std::make_pair(2, 8), Transform(0, 1.0f, 0, 0, 0, 0)));
	for(int optimizer : availableOptimizers())
	{
		for(int threads : {1, 4})
		{
			SCOPED_TRACE(uFormat("optimizer=%d threads=%d", optimizer, threads));
			Result r = search(s, optimizer, defaultOptions(threads), LoopClosureLocalSearch::CustomCandidateFilterCallback(), 0, wrong);
			EXPECT_EQ((std::set<std::pair<int, int> >{{1,9}, {3,7}, {4,6}}), r.pairs());
		}
	}
}

TEST(LoopClosureLocalSearchTest, CancelReturnsTheLoopClosuresFoundSoFar)
{
	// Canceled at the first loop closure added: the ones found so far are
	// returned, the caller decides to keep them or not
	const Scenario s = makeScenario();
	CancelState cancel;
	for(int optimizer : availableOptimizers())
	{
		SCOPED_TRACE(uFormat("optimizer=%d", optimizer));
		Result r = search(s, optimizer, defaultOptions(), LoopClosureLocalSearch::CustomCandidateFilterCallback(), &cancel);
		EXPECT_TRUE(r.canceled);
		EXPECT_GE(r.returned, 1);
		EXPECT_EQ(r.returned, (int)r.loopClosures.size());
		EXPECT_LT(r.returned, 4);
		for(const std::pair<int, int> & pair : r.pairs())
		{
			EXPECT_EQ(1u, kExpected.count(pair)) << pair.first << "->" << pair.second;
		}

		r = search(s, optimizer, defaultOptions());
		EXPECT_FALSE(r.canceled);
	}
}

TEST(LoopClosureLocalSearchTest, NodeLoaderLoadsTheDataRequiredByTheRegistration)
{
	// Expected (withScan, withWords) for each registration approach
	struct Case
	{
		int strategy;
		bool proximityBySpace;
		bool reextractFeatures;
		bool scan;
		bool words;
	};
	const std::vector<Case> cases = {
		{0, true, false, false, true},  // visual: features
		{1, true, false, true, false},  // ICP with guess: scan only
		{1, false, false, true, true},  // ICP without guess: features for the guess
		{2, true, false, true, true},   // visual + ICP: both
		{0, true, true, false, false}}; // visual, features re-extracted (from images)
	const Scenario s = makeScenario();
	for(const Case & k : cases)
	{
		SCOPED_TRACE(uFormat("Reg/Strategy=%d RGBD/ProximityBySpace=%d RGBD/LoopClosureReextractFeatures=%d", k.strategy, k.proximityBySpace?1:0, k.reextractFeatures?1:0));
		ParametersMap params;
		params[Parameters::kRegStrategy()] = uNumber2Str(k.strategy);
		params[Parameters::kRGBDProximityBySpace()] = uBool2Str(k.proximityBySpace);
		params[Parameters::kRGBDLoopClosureReextractFeatures()] = uBool2Str(k.reextractFeatures);
		std::set<std::pair<bool, bool> > requested;
		UMutex mutex;
		LoopClosureLocalSearch search(
				params,
				defaultOptions(),
				[&](int id, bool withScan, bool withWords) {
					UScopeMutex lock(mutex);
					requested.insert(std::make_pair(withScan, withWords));
					return Signature(id, s.mapIds.at(id), 0);
				},
				[](Signature &, Signature &, const Transform &, RegistrationInfo *) {
					return Transform(); // not reached if the nodes miss the data required
				});
		std::list<Link> loopClosures;
		std::map<int, Transform> optimizedPoses;
		search.detect(s.poses, s.links, s.mapIds, 1, 0, loopClosures, optimizedPoses);
		EXPECT_EQ((std::set<std::pair<bool, bool> >{{k.scan, k.words}}), requested);
	}
}

TEST(LoopClosureLocalSearchTest, IterationsClusterThePosesOptimizedByThePreviousOnes)
{
	// Large drift (0.6 m per step back, odometry std 1 m): only (4,6) is within
	// the cluster radius at first. Each loop closure added corrects the drift
	// of the next nodes, bringing the next pair within the radius at the next
	// iteration.
	const Scenario s = makeScenario(1, 0.6f, 1.0);
	for(int optimizer : availableOptimizers())
	{
		SCOPED_TRACE(uFormat("optimizer=%d", optimizer));
		SearchOptions options = defaultOptions();
		Result r = search(s, optimizer, options);
		EXPECT_EQ((std::set<std::pair<int, int> >{{4,6}}), r.pairs());

		options.iterations = 4;
		r = search(s, optimizer, options);
		EXPECT_EQ(kExpected, r.pairs());
	}
}

TEST(LoopClosureLocalSearchTest, SessionOptionsAreAppliedBeforeTheCustomCandidateFilter)
{
	// The custom filter can be costly (e.g., a graph search per pair): it is
	// not called with the pairs excluded by the intra/inter-session options.
	const Scenario s = makeScenario(2); // back in another session
	for(bool inter : {true, false})
	{
		SCOPED_TRACE(inter?"inter-session only":"intra-session only");
		SearchOptions options = defaultOptions();
		options.clusterRadiusMax = 1.5f; // with consecutive nodes, for intra-session pairs
		options.intraSession = !inter;
		options.interSession = inter;
		std::set<std::pair<int, int> > filtered;
		UMutex mutex;
		search(s, availableOptimizers().empty()?Optimizer::kTypeTORO:availableOptimizers()[0], options, [&](int from, int to) {
			UScopeMutex lock(mutex);
			filtered.insert(std::make_pair(from, to));
			return true;
		});
		EXPECT_FALSE(filtered.empty());
		for(const std::pair<int, int> & pair : filtered)
		{
			EXPECT_EQ(inter, s.mapIds.at(pair.first) != s.mapIds.at(pair.second)) << pair.first << "->" << pair.second;
		}
	}
}
