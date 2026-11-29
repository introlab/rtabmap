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

#include "LoopClosureLocalSearch.h"

#include "rtabmap/core/Optimizer.h"
#include "rtabmap/core/Graph.h"
#include "rtabmap/core/Signature.h"
#include "rtabmap/core/RegistrationInfo.h"
#include "rtabmap/core/ProgressState.h"
#include <rtabmap/utilite/ULogger.h>
#include <rtabmap/utilite/UTimer.h>
#include <rtabmap/utilite/UConversion.h>
#include <rtabmap/utilite/UStl.h>
#include <rtabmap/utilite/UMutex.h>
#include <algorithm>
#include <list>
#include <memory>
#include <set>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace rtabmap {

LoopClosureLocalSearch::LoopClosureLocalSearch(
		const ParametersMap & parameters,
		const Options & options,
		const NodeLoader & nodeLoader,
		const Registration & registration) :
	parameters_(parameters),
	options_(options),
	nodeLoader_(nodeLoader),
	registration_(registration),
	informationFromCovariance_([](const cv::Mat & covariance) {return cv::Mat(covariance.inv());}),
	proximityBySpace_(Parameters::defaultRGBDProximityBySpace()),
	optimizeFromGraphEnd_(Parameters::defaultRGBDOptimizeFromGraphEnd()),
	optimizationMaxError_(Parameters::defaultRGBDOptimizeMaxError())
{
	UASSERT(nodeLoader_);
	UASSERT(registration_);
	Parameters::parse(parameters_, Parameters::kRGBDProximityBySpace(), proximityBySpace_);
	Parameters::parse(parameters_, Parameters::kRGBDOptimizeFromGraphEnd(), optimizeFromGraphEnd_);
	Parameters::parse(parameters_, Parameters::kRGBDOptimizeMaxError(), optimizationMaxError_);
}

int LoopClosureLocalSearch::detect(
		const std::map<int, Transform> & posesIn,
		const std::multimap<int, Link> & linksIn,
		const std::map<int, int> & mapIds,
		const ProgressState * processState,
		std::list<Link> & loopClosures,
		std::map<int, Transform> & optimizedPosesOut)
{
	const float clusterRadiusMax = options_.clusterRadiusMax;
	const float clusterRadiusMin = options_.clusterRadiusMin;
	const float clusterAngle = options_.clusterAngle;
	const int iterations = options_.iterations;
	const bool intraSession = options_.intraSession;
	const bool interSession = options_.interSession;
	const int toFromMapId = options_.toFromMapId;
	const int fromNodeId = options_.fromNodeId;
	const int toNodeId = options_.toNodeId;
	const bool keepLoopClosuresOnCancel = options_.keepLoopClosuresOnCancel;
	const int cacheSizeMB = options_.cacheSizeMB;
	int threads = options_.threads;
	UASSERT(iterations>0);

	std::list<Link> loopClosuresAdded;
	std::multimap<int, int> checkedLoopClosures;

	std::map<int, Transform> poses = posesIn;
	std::multimap<int, Link> links = linksIn;
	std::map<int, Transform> posesToCheckLoopClosures;
	for(std::map<int, int>::const_iterator iter=mapIds.begin(); iter!=mapIds.end(); ++iter)
	{
		std::map<int, Transform>::const_iterator jter = poses.find(iter->first);
		if(jter != poses.end())
		{
			posesToCheckLoopClosures.insert(*jter);
		}
	}

	// Candidates are processed in batches of "threads" independent clusters
	// (no node in common): each one is registered and validated in parallel
	// against the graph as it was at the beginning of the batch.
#ifdef _OPENMP
	if(threads <= 0)
	{
		threads = omp_get_max_threads();
	}
#else
	if(threads > 1)
	{
		UWARN("RTAB-Map is not built with OpenMP support, detecting more loop closures with 1 thread instead of %d.", threads);
	}
	threads = 1;
#endif
	threads = std::max(threads, 1);

	// Registration is done in parallel with the single registration object of
	// Memory, which is safe only when the features and scans are already in
	// the nodes (not re-extracted, not loaded from the database during
	// registration) and the pipeline doesn't use non thread-safe resources.
	int regStrategy = Parameters::defaultRegStrategy();
	bool reextractFeatures = Parameters::defaultRGBDLoopClosureReextractFeatures();
	bool localBundle = Parameters::defaultRGBDLocalBundleOnLoopClosure();
	int nnType = Parameters::defaultVisCorNNType();
	Parameters::parse(parameters_, Parameters::kRegStrategy(), regStrategy);
	Parameters::parse(parameters_, Parameters::kRGBDLoopClosureReextractFeatures(), reextractFeatures);
	Parameters::parse(parameters_, Parameters::kRGBDLocalBundleOnLoopClosure(), localBundle);
	Parameters::parse(parameters_, Parameters::kVisCorNNType(), nnType);
	// Without re-extraction, visual registration can only work with the features saved in the nodes
	bool visualFeaturesRequired = !reextractFeatures && (regStrategy != 1 || !proximityBySpace_);
	// ICP cannot work without scans
	bool scanRequired = regStrategy != 0;
	bool parallelRegistration = threads > 1;
	if(threads > 1)
	{
		std::string reason;
		if(reextractFeatures)
		{
			reason = uFormat("%s is true", Parameters::kRGBDLoopClosureReextractFeatures().c_str());
		}
		else if(localBundle)
		{
			reason = uFormat("%s is true", Parameters::kRGBDLocalBundleOnLoopClosure().c_str());
		}
		else if(nnType == 6 || nnType == 10)
		{
			reason = uFormat("%s=%d (learned matcher)", Parameters::kVisCorNNType().c_str(), nnType);
		}
		if(!reason.empty())
		{
			parallelRegistration = false;
			UWARN("Registrations of the loop closure candidates are done one at a time "
				  "(only the graph optimizations are done in parallel) because %s.", reason.c_str());
		}
	}
	UINFO("Detecting more loop closures with %d thread(s) (parallel registration=%s)", threads, parallelRegistration?"true":"false");

	// One optimizer per thread, the first one is also used outside the parallel parts
	std::vector<std::unique_ptr<Optimizer> > ownedOptimizers;
	std::vector<Optimizer *> optimizers;
	for(int k=0; k<threads; ++k)
	{
		ownedOptimizers.emplace_back(Optimizer::create(parameters_));
		optimizers.push_back(ownedOptimizers.back().get());
	}
	Optimizer * optimizer = optimizers[0];
	if(optimizer->iterations() <= 0)
	{
		UERROR("Cannot detect more loop closures if graph optimization iterations = 0");
		return -1;
	}

	// Optimize "poses" with "links" and "newLinks" from rootId and check the graph errors.
	// Return an empty string if accepted, otherwise the reason of the rejection.
	// "poses" and "links" are not modified, so it can be called in parallel.

	auto validateLinks = [&](
			Optimizer * optimizer,
			int rootId,
			const std::vector<Link> & newLinks,
			std::map<int, Transform> & optimizedPoses,
			std::multimap<int, Link> & linksOut,
			int * iterationsDone = 0) -> std::string
	{
		std::multimap<int, Link> linksIn = links;
		for(size_t k=0; k<newLinks.size(); ++k)
		{
			linksIn.insert(std::make_pair(newLinks[k].from(), newLinks[k]));
		}
		UASSERT(poses.find(rootId) != poses.end());
		optimizedPoses.clear();
		linksOut.clear();
		optimizer->getConnectedGraph(rootId, poses, linksIn, optimizedPoses, linksOut);
		UASSERT(optimizedPoses.find(rootId) != optimizedPoses.end());
		// getConnectedGraph() recomputes the poses by chaining the links from
		// the root. Start instead from the current optimized graph, so that
		// the optimization only has to absorb the new links: it converges in
		// a few iterations and doesn't fall in a local minimum that the
		// chained poses could lead to on large graphs.
		for(std::map<int, Transform>::iterator iter=optimizedPoses.begin(); iter!=optimizedPoses.end(); ++iter)
		{
			std::map<int, Transform>::const_iterator jter = poses.find(iter->first);
			if(jter != poses.end())
			{
				iter->second = jter->second;
			}
		}
		optimizedPoses = optimizer->optimize(rootId, optimizedPoses, linksOut, 0, 0, iterationsDone);
		if(optimizedPoses.empty())
		{
			return "graph optimization has failed!";
		}
		return graph::checkMaxGraphErrors(optimizedPoses, linksOut, optimizationMaxError_, optimizer->isRobust(), optimizer->isSlam2d());
	};

	struct Candidate
	{
		int from = 0;
		int to = 0;
		int clusterIndex = 0;
		int rootId = 0;
		Signature fromS;
		Signature toS;
		Transform guess;
		Transform t;
		RegistrationInfo info;
		Link link;
		std::map<int, Transform> optimizedPoses;
		std::string rejection;
		std::vector<bool> coversUnverified; // which unverified loop closures were in the validated graph
		bool processed = false;
		double loadingTime = 0.0;
		double registrationTime = 0.0;
		double optimizationTime = 0.0;
		int optimizationIterations = 0;
	};

	bool canceled = false;

	// Cache of the loaded nodes: with a large cluster radius, a node is part of
	// many candidates, so it would be loaded again and again from the database.
	// The least recently used nodes are removed when it is over its size.
	struct NodeCache
	{
		struct Entry
		{
			Signature node;
			size_t bytes;
			std::list<int>::iterator lruIter;
		};
		UMutex mutex;
		std::map<int, Entry> nodes;
		std::list<int> lru; // most recently used first
		size_t bytes = 0;
		size_t maxBytes = 0;
		int hits = 0;
		int misses = 0;
	} nodeCache;
	nodeCache.maxBytes = cacheSizeMB>0?size_t(cacheSizeMB)*1024*1024:0;
	auto loadNode = [&](int id) -> Signature
	{
		if(nodeCache.maxBytes > 0)
		{
			UScopeMutex lock(nodeCache.mutex);
			std::map<int, NodeCache::Entry>::iterator iter = nodeCache.nodes.find(id);
			if(iter != nodeCache.nodes.end())
			{
				nodeCache.lru.splice(nodeCache.lru.begin(), nodeCache.lru, iter->second.lruIter);
				++nodeCache.hits;
				return iter->second.node; // shares the data (not modified by the registration)
			}
		}
		Signature node = nodeLoader_(id);
		if(nodeCache.maxBytes > 0)
		{
			size_t bytes = node.getMemoryUsed();
			UScopeMutex lock(nodeCache.mutex);
			++nodeCache.misses;
			if(nodeCache.nodes.find(id) == nodeCache.nodes.end()) // not loaded by another thread meanwhile
			{
				nodeCache.lru.push_front(id);
				NodeCache::Entry entry = {node, bytes, nodeCache.lru.begin()};
				nodeCache.nodes.insert(std::make_pair(id, entry));
				nodeCache.bytes += bytes;
				while(nodeCache.bytes > nodeCache.maxBytes && nodeCache.lru.size() > 1)
				{
					std::map<int, NodeCache::Entry>::iterator oldest = nodeCache.nodes.find(nodeCache.lru.back());
					nodeCache.bytes -= oldest->second.bytes;
					nodeCache.nodes.erase(oldest);
					nodeCache.lru.pop_back();
				}
			}
		}
		return node;
	};
	for(int n=0; n<iterations && !canceled; ++n)
	{
		UINFO("Looking for more loop closures, clustering poses... (iteration=%d/%d, radius=%f m angle=%f rad)",
				n+1, iterations, clusterRadiusMax, clusterAngle);

		std::multimap<int, int> clusters = graph::radiusPosesClustering(
				posesToCheckLoopClosures,
				clusterRadiusMax,
				clusterAngle);

		UINFO("Looking for more loop closures: clustering poses... found %ld clusters.", clusters.size());

		if(toFromMapId >=0)
		{
			size_t clustersBefore = clusters.size();
			for(std::multimap<int, int>::iterator iter=clusters.begin(); iter!=clusters.end();)
			{
				int mapId = uValue(mapIds, iter->first, 0);
				if(mapId != toFromMapId)
				{
					iter = clusters.erase(iter);
				}
				else {
					++iter;
				}
			}
			UINFO("Looking for more loop closures: filtered %ld/%ld clusters for map session %d.", clustersBefore-clusters.size(), clustersBefore, toFromMapId);
			if(clusters.empty())
			{
				UERROR("No clusters belong to mapId %d, aborting.", toFromMapId);
				break;
			}
		}

		if(fromNodeId > 0 || toNodeId > 0)
		{
			// Clusters are symmetric (a->b and b->a), so filtering on the first
			// node keeps the pairs with at least one node in the range.
			size_t clustersBefore = clusters.size();
			for(std::multimap<int, int>::iterator iter=clusters.begin(); iter!=clusters.end();)
			{
				if((fromNodeId > 0 && iter->first < fromNodeId) ||
				   (toNodeId > 0 && iter->first > toNodeId))
				{
					iter = clusters.erase(iter);
				}
				else
				{
					++iter;
				}
			}
			UINFO("Looking for more loop closures: filtered %ld/%ld clusters outside node range [%d,%d].", clustersBefore-clusters.size(), clustersBefore, fromNodeId, toNodeId);
			if(clusters.empty())
			{
				UWARN("No clusters with nodes in range [%d,%d] (0=unbounded), aborting.", fromNodeId, toNodeId);
				break;
			}
		}

		if(candidateFilter_)
		{
			size_t clustersBefore = clusters.size();
			for(std::multimap<int, int>::iterator iter=clusters.begin(); iter!=clusters.end();)
			{
				if(!candidateFilter_(iter->first, iter->second))
				{
					iter = clusters.erase(iter);
				}
				else
				{
					++iter;
				}
			}
			UINFO("Looking for more loop closures: filtered %ld/%ld clusters for %s.",
				clustersBefore-clusters.size(), clustersBefore, candidateFilterDescription_.c_str());
		}

		// Candidates in clusters order
		// Only the ids, as there can be a lot of candidates
		struct PendingCandidate
		{
			int from;
			int to;
			int clusterIndex;
		};
		std::list<PendingCandidate> pending;
		{
			int i=0;
			std::set<std::pair<int, int> > added;
			for(std::multimap<int, int>::iterator iter=clusters.begin(); iter!= clusters.end(); ++iter, ++i)
			{
				int from = std::min(iter->first, iter->second);
				int to = std::max(iter->first, iter->second);

				int mapIdFrom = uValue(mapIds, from, 0);
				int mapIdTo = uValue(mapIds, to, 0);

				if(((interSession && mapIdFrom != mapIdTo) ||
				    (intraSession && mapIdFrom == mapIdTo)) &&
				   added.find(std::make_pair(from, to)) == added.end() &&
				   rtabmap::graph::findLink(links, from, to) == links.end())
				{
					bool alreadyChecked = false;
					for(std::multimap<int, int>::iterator jter = checkedLoopClosures.lower_bound(from);
						!alreadyChecked && jter!=checkedLoopClosures.end() && jter->first == from;
						++jter)
					{
						alreadyChecked = to == jter->second;
					}
					if(!alreadyChecked)
					{
						added.insert(std::make_pair(from, to));
						PendingCandidate candidate = {from, to, i};
						pending.push_back(candidate);
					}
				}
			}
		}

		std::set<int> addedLinks; // only one loop closure per node per iteration
		// Loop closures added to the graph that passed their validation, but
		// not yet validated together with the others of their batch.
		std::vector<Candidate> unverified;

		int totalCandidates = 0; // set below, when the candidates are listed

		// Add the loop closure to the results. Return false if the detection
		// is canceled and the loop closures should not be kept.
		auto confirm = [&](const Candidate & c) -> bool
		{
			loopClosuresAdded.push_back(c.link);
			int progress = totalCandidates>0?(100*(totalCandidates - (int)pending.size()))/totalCandidates:100;
			std::string msg = uFormat("Iteration %d/%d: Added loop closure %d->%d! (cluster %d/%d, %d%% of candidates done, registration=%fs, optimization=%fs, %d iterations)",
					n+1, iterations, c.from, c.to, c.clusterIndex+1, (int)clusters.size(), progress, c.registrationTime, c.optimizationTime, c.optimizationIterations);
			UINFO("%s", msg.c_str());
			if(processState && !canceled && !processState->callback(msg))
			{
				if(!keepLoopClosuresOnCancel)
				{
					return false;
				}
				// keep the other loop closures, they are already validated
				canceled = true;
			}
			return true;
		};

		// Remove an unverified loop closure from the graph
		auto removeLink = [&](const Candidate & c)
		{
			for(std::multimap<int, Link>::iterator iter=links.lower_bound(c.from); iter!=links.end() && iter->first == c.from; ++iter)
			{
				if(iter->second.to() == c.to && iter->second.type() == Link::kUserClosure)
				{
					links.erase(iter);
					break;
				}
			}
			addedLinks.erase(c.from);
			addedLinks.erase(c.to);
		};

		// Validate together loop closures already in the graph. Loop
		// closures not in the same connected graph are optimized separately.
		// Single-threaded: used only when needed.
		auto jointValidation = [&](const std::vector<Candidate*> & toCheck, std::string & rejection) -> bool
		{
			std::map<int, Transform> jointPoses;
			std::list<Candidate*> remaining(toCheck.begin(), toCheck.end());
			UTimer timer;
			while(!remaining.empty() && rejection.empty())
			{
				std::map<int, Transform> optimizedPoses;
				std::multimap<int, Link> linksOut;
				rejection = validateLinks(optimizer, remaining.front()->rootId, std::vector<Link>(), optimizedPoses, linksOut);
				uInsert(jointPoses, optimizedPoses);
				size_t remainingBefore = remaining.size();
				for(std::list<Candidate*>::iterator iter=remaining.begin(); iter!=remaining.end();)
				{
					if(graph::findLink(linksOut, (*iter)->from, (*iter)->to) != linksOut.end())
					{
						iter = remaining.erase(iter);
					}
					else
					{
						++iter;
					}
				}
				UASSERT(remaining.size() < remainingBefore);
			}
			UINFO("Joint validation of %d loop closures: %s (%fs)", (int)toCheck.size(), rejection.empty()?"accepted":"rejected", timer.ticks());
			if(rejection.empty())
			{
				uInsert(poses, jointPoses);
			}
			return rejection.empty();
		};

		// Loop closures valid individually but not together: check them again
		// one by one (in clusters order), each one against the graph with the
		// ones kept before it, to keep the ones that fit. Return the ones kept
		// (back in the graph), the others are removed from the graph.
		auto checkOneByOne = [&](std::vector<Candidate*> toCheck) -> std::vector<Candidate*>
		{
			std::sort(toCheck.begin(), toCheck.end(), [](const Candidate * a, const Candidate * b) {
				return a->clusterIndex < b->clusterIndex;
			});
			for(size_t k=0; k<toCheck.size(); ++k)
			{
				removeLink(*toCheck[k]);
			}
			std::vector<Candidate*> kept;
			for(size_t k=0; k<toCheck.size(); ++k)
			{
				Candidate & c = *toCheck[k];
				std::map<int, Transform> optimizedPoses;
				std::multimap<int, Link> linksOut;
				std::string rejection = validateLinks(optimizer, c.rootId, std::vector<Link>(1, c.link), optimizedPoses, linksOut);
				if(rejection.empty())
				{
					links.insert(std::make_pair(c.from, c.link));
					addedLinks.insert(c.from);
					addedLinks.insert(c.to);
					uInsert(poses, optimizedPoses);
					kept.push_back(&c);
				}
				else
				{
					UWARN("Rejecting edge %d->%d (checked again alone after being rejected with others) because %s",
							c.from, c.to, rejection.c_str());
				}
			}
			return kept;
		};

		totalCandidates = (int)pending.size();
		int nextProgress = 10; // report progress at each 10% of the candidates
		UINFO("Iteration %d/%d: %d loop closure candidates to check (%d clusters).", n+1, iterations, totalCandidates, (int)clusters.size());
		while(!pending.empty() && !canceled)
		{
			if(processState && processState->isCanceled())
			{
				if(!keepLoopClosuresOnCancel)
				{
					return -1;
				}
				canceled = true;
				break;
			}

			// Each thread picks the next candidate independent of the others
			// in progress (no node in common, nor with the loop closures already
			// added in this iteration), registers it and, if the registration
			// succeeded, validates it against the graph of the beginning of the
			// batch. A candidate whose registration failed doesn't change the
			// graph, so its thread picks another one. No more candidates are
			// picked once "threads" candidates are validating: as most
			// registrations fail, all idle threads keep searching for the last
			// ones (instead of one thread alone while the others wait). The
			// registrations in progress then finish, and are validated in this
			// batch if they succeed (so a batch can have up to about twice
			// "threads" validations). The batch ends when all threads are done.
			std::list<Candidate> batch; // stable references
			std::set<int> batchNodes;
			int inProgress = 0; // picked, not registered yet
			int validating = 0; // registered, validating or validated
			// Picking is done one at a time. If registration is not thread-safe,
			// loading and registration are done under the same lock.
			UMutex pickMutex;
			double batchLoadingTime = 0.0;
			UTimer batchTimer;

			// Called with pickMutex locked: pick the next candidate and reserve its
			// nodes. Return 0 if no more candidates can be picked.
			auto pickNext = [&]() -> Candidate *
			{
				while(validating < threads &&
					  !(processState && processState->isCanceled()))
				{
					std::list<PendingCandidate>::iterator iter=pending.begin();
					for(; iter!=pending.end(); ++iter)
					{
						if(addedLinks.find(iter->from) != addedLinks.end() ||
						   addedLinks.find(iter->to) != addedLinks.end())
						{
							break; // will be removed below
						}
						if(batchNodes.find(iter->from) == batchNodes.end() &&
						   batchNodes.find(iter->to) == batchNodes.end())
						{
							break; // independent of the candidates in progress
						}
						// else depends on a candidate in progress, keep it for later
					}
					if(iter == pending.end())
					{
						return 0;
					}
					PendingCandidate candidate = *iter;
					pending.erase(iter);
					if(addedLinks.find(candidate.from) != addedLinks.end() ||
					   addedLinks.find(candidate.to) != addedLinks.end())
					{
						continue; // only one loop closure per node per iteration
					}
					// Reverify if in the bounds with the current optimized graph
					Transform delta = poses.at(candidate.from).inverse() * poses.at(candidate.to);
					if(delta.getNorm() >= clusterRadiusMax ||
					   delta.getNorm() < clusterRadiusMin)
					{
						continue;
					}

					checkedLoopClosures.insert(std::make_pair(candidate.from, candidate.to));
					batch.push_back(Candidate());
					Candidate & c = batch.back();
					c.from = candidate.from;
					c.to = candidate.to;
					c.clusterIndex = candidate.clusterIndex;
					batchNodes.insert(c.from);
					batchNodes.insert(c.to);
					++inProgress;
					return &c;
				}
				return 0;
			};

#ifdef _OPENMP
			#pragma omp parallel num_threads(threads)
#endif
			{
				int k = 0; // one optimizer per thread
#ifdef _OPENMP
				k = omp_get_thread_num();
#endif
				UASSERT(k < (int)optimizers.size());
				while(true)
				{
					Candidate * c = 0;
					{
						UScopeMutex lock(pickMutex);
						c = pickNext();
					}
					if(c == 0)
					{
						break;
					}

					// Load the nodes. Memory is only read here (and the database
					// driver serializes its own accesses), so it is done in
					// parallel, unless registration is not thread-safe.
					UTimer timer;
					if(parallelRegistration)
					{
						c->fromS = loadNode(c->from);
						c->toS = loadNode(c->to);
					}
					else
					{
						UScopeMutex lock(pickMutex);
						c->fromS = loadNode(c->from);
						c->toS = loadNode(c->to);
					}
					c->loadingTime = timer.ticks();
					UASSERT(c->fromS.getWeight()>=0);
					UASSERT(c->toS.getWeight()>=0);
					bool skip = false;
					if(visualFeaturesRequired &&
					   (c->fromS.getWordsKpts().empty() || c->fromS.getWordsDescriptors().empty() ||
						c->toS.getWordsKpts().empty() || c->toS.getWordsDescriptors().empty()))
					{
						UDEBUG("Skipping %d->%d, nodes without features (features are not re-extracted)", c->from, c->to);
						skip = true;
					}
					else if(scanRequired &&
					   (c->fromS.sensorData().laserScanCompressed().isEmpty() ||
						c->toS.sensorData().laserScanCompressed().isEmpty()))
					{
						UDEBUG("Skipping %d->%d, nodes without scan (required by %s=%d)", c->from, c->to, Parameters::kRegStrategy().c_str(), regStrategy);
						skip = true;
					}
					if(skip)
					{
						c->fromS = Signature();
						c->toS = Signature();
						UScopeMutex lock(pickMutex);
						batchNodes.erase(c->from);
						batchNodes.erase(c->to);
						--inProgress;
						c->processed = true;
						continue;
					}
					if(proximityBySpace_)
					{
						c->guess = poses.at(c->from).inverse() * poses.at(c->to);
					}
					// use first node of the map containing from
					c->rootId = c->from;
					for(std::map<int, Transform>::iterator ster=posesToCheckLoopClosures.begin(); ster!=posesToCheckLoopClosures.end(); ++ster)
					{
						if(uValue(mapIds, ster->first, 0) == c->fromS.mapId())
						{
							c->rootId = ster->first;
							break;
						}
					}

					if(parallelRegistration)
					{
						c->t = registration_(c->fromS, c->toS, c->guess, &c->info);
					}
					else
					{
						UScopeMutex lock(pickMutex);
						c->t = registration_(c->fromS, c->toS, c->guess, &c->info);
					}
					c->registrationTime = timer.ticks();
					// The nodes are not needed anymore: free them now, as a batch
					// can contain many candidates if their registration fails.
					c->fromS = Signature();
					c->toS = Signature();
					if(c->t.isNull())
					{
						// doesn't change the graph, free its nodes for the next candidates
						UScopeMutex lock(pickMutex);
						batchNodes.erase(c->from);
						batchNodes.erase(c->to);
						--inProgress;
						c->processed = true;
						continue;
					}
					{
						UScopeMutex lock(pickMutex);
						--inProgress;
						++validating;
					}
					c->link = Link(c->from, c->to, Link::kUserClosure, c->t, informationFromCovariance_(c->info.covariance));
					std::multimap<int, Link> linksOut;
					c->rejection = validateLinks(optimizers[k], c->rootId, std::vector<Link>(1, c->link), c->optimizedPoses, linksOut, &c->optimizationIterations);
					UASSERT(graph::findLink(linksOut, c->from, c->to) != linksOut.end());
					// unverified loop closures that were in the validated graph
					c->coversUnverified.resize(unverified.size());
					for(size_t i=0; i<unverified.size(); ++i)
					{
						c->coversUnverified[i] = graph::findLink(linksOut, unverified[i].from, unverified[i].to) != linksOut.end();
					}
					c->optimizationTime = timer.ticks();
					c->processed = true;
				}
			}

			double batchProcessingTime = batchTimer.ticks();
			for(std::list<Candidate>::iterator iter=batch.begin(); iter!=batch.end(); ++iter)
			{
				batchLoadingTime += iter->loadingTime;
			}
			if(processState && processState->isCanceled() && !keepLoopClosuresOnCancel)
			{
				return -1;
			}

			std::vector<Candidate*> passed;
			std::vector<Candidate*> failed;
			for(std::list<Candidate>::iterator iter=batch.begin(); iter!=batch.end(); ++iter)
			{
				Candidate & c = *iter;
				if(c.processed && !c.t.isNull())
				{
					if(c.rejection.empty())
					{
						passed.push_back(&c);
					}
					else
					{
						failed.push_back(&c);
					}
				}
			}

			// A validation that passed with unverified loop closures in its
			// graph proves that they are valid together.
			std::vector<bool> verified(unverified.size(), false);
			for(size_t k=0; k<passed.size(); ++k)
			{
				for(size_t i=0; i<unverified.size(); ++i)
				{
					verified[i] = verified[i] || passed[k]->coversUnverified[i];
				}
			}

			// A validation that failed with unverified loop closures in its
			// graph is ambiguous: the candidate may be wrong, or the unverified
			// loop closures together. Validate them together to know.
			std::vector<Candidate*> ambiguous;
			std::vector<Candidate*> recheck;
			{
				std::vector<bool> isAmbiguous(unverified.size(), false);
				for(size_t k=0; k<failed.size(); ++k)
				{
					bool coversUnverified = false;
					for(size_t i=0; i<unverified.size(); ++i)
					{
						if(failed[k]->coversUnverified[i] && !verified[i])
						{
							isAmbiguous[i] = true;
							coversUnverified = true;
						}
					}
					if(coversUnverified)
					{
						recheck.push_back(failed[k]);
					}
				}
				for(size_t i=0; i<unverified.size(); ++i)
				{
					if(isAmbiguous[i])
					{
						ambiguous.push_back(&unverified[i]);
					}
				}
			}
			std::set<std::pair<int, int> > rejectedUnverified;
			if(!ambiguous.empty())
			{
				std::string rejection;
				if(jointValidation(ambiguous, rejection))
				{
					// the failed candidates are wrong
					for(size_t k=0; k<ambiguous.size(); ++k)
					{
						verified[ambiguous[k] - &unverified[0]] = true;
					}
					recheck.clear();
				}
				else
				{
					// Check them again one by one to keep the ones that fit
					std::string ids;
					for(size_t k=0; k<ambiguous.size(); ++k)
					{
						ids += uFormat("%s%d->%d", k>0?", ":"", ambiguous[k]->from, ambiguous[k]->to);
					}
					UWARN("%d loop closures (%s) valid individually but not together (%s), checking them again one by one.",
							(int)ambiguous.size(), ids.c_str(), rejection.c_str());
					std::vector<Candidate*> kept = checkOneByOne(ambiguous);
					for(size_t k=0; k<ambiguous.size(); ++k)
					{
						if(std::find(kept.begin(), kept.end(), ambiguous[k]) != kept.end())
						{
							verified[ambiguous[k] - &unverified[0]] = true;
						}
						else
						{
							rejectedUnverified.insert(std::make_pair(ambiguous[k]->from, ambiguous[k]->to));
						}
					}
				}
			}

			for(size_t k=0; k<failed.size(); ++k)
			{
				const Candidate & c = *failed[k];
				if(std::find(recheck.begin(), recheck.end(), failed[k]) == recheck.end())
				{
					UWARN("Rejecting edge %d->%d because %s (registration=%fs, optimization=%fs, %d iterations)",
							c.from, c.to, c.rejection.c_str(), c.registrationTime, c.optimizationTime, c.optimizationIterations);
				}
			}
			// The failed candidates that were validated with the rejected
			// loop closures are checked again without them.
			for(std::vector<Candidate*>::reverse_iterator iter=recheck.rbegin(); iter!=recheck.rend(); ++iter)
			{
				Candidate c = **iter;
				UINFO("Edge %d->%d will be checked again without the rejected loop closures.", c.from, c.to);
				for(std::multimap<int, int>::iterator jter = checkedLoopClosures.lower_bound(c.from);
					jter!=checkedLoopClosures.end() && jter->first == c.from;
					++jter)
				{
					if(jter->second == c.to)
					{
						checkedLoopClosures.erase(jter);
						break;
					}
				}
				PendingCandidate reset = {c.from, c.to, c.clusterIndex};
				pending.push_front(reset);
			}

			// Confirm the verified loop closures, remove them and the rejected
			// ones from the unverified list.
			bool abort = false;
			{
				std::vector<Candidate> stillUnverified;
				for(size_t i=0; i<unverified.size(); ++i)
				{
					if(verified[i])
					{
						abort = abort || !confirm(unverified[i]);
					}
					else if(rejectedUnverified.find(std::make_pair(unverified[i].from, unverified[i].to)) == rejectedUnverified.end())
					{
						stillUnverified.push_back(unverified[i]);
					}
				}
				unverified = stillUnverified;
			}

			// Add the loop closures that passed in this batch. A single one is
			// already verified by its own validation (with all the other loop
			// closures in its graph). Multiple ones have not been validated
			// together yet: they will be with the next validations including
			// them, or explicitly if needed.
			for(size_t k=0; k<passed.size(); ++k)
			{
				Candidate & c = *passed[k];
				addedLinks.insert(c.from);
				addedLinks.insert(c.to);
				links.insert(std::make_pair(c.from, c.link));
				uInsert(poses, c.optimizedPoses);
				if(passed.size() == 1)
				{
					abort = abort || !confirm(c);
				}
				else
				{
					unverified.push_back(c);
					unverified.back().optimizedPoses.clear(); // free memory
				}
			}
			if(abort)
			{
				return -1;
			}

			UINFO("Batch of %d candidates (%d validated): loading=%fs, loading+registration+validation=%fs, joint optimization=%fs, passed=%d, unverified=%d, rechecked=%d%s",
					(int)batch.size(), validating, batchLoadingTime, batchProcessingTime, batchTimer.ticks(), (int)passed.size(), (int)unverified.size(), (int)recheck.size(),
					nodeCache.maxBytes>0?uFormat(", node cache: %d nodes, %d MB, hits=%d misses=%d",
							(int)nodeCache.nodes.size(), int(nodeCache.bytes/(1024*1024)), nodeCache.hits, nodeCache.misses).c_str():"");

			int progress = totalCandidates>0?(100*(totalCandidates - (int)pending.size()))/totalCandidates:100;
			if(progress >= nextProgress && !batch.empty())
			{
				nextProgress = (progress/10+1)*10;
				const Candidate & last = batch.back();
				std::string msg = uFormat("Iteration %d/%d: %d%% done (%d/%d candidates), current cluster %d->%d (%d/%d), %d loop closures found so far.",
						n+1, iterations, progress, totalCandidates - (int)pending.size(), totalCandidates,
						last.from, last.to, last.clusterIndex+1, (int)clusters.size(), (int)loopClosuresAdded.size());
				UINFO("%s", msg.c_str());
			}
		}

		// Validate together the loop closures not verified yet
		if(!unverified.empty())
		{
			std::vector<Candidate*> toCheck;
			for(size_t i=0; i<unverified.size(); ++i)
			{
				toCheck.push_back(&unverified[i]);
			}
			std::string rejection;
			if(jointValidation(toCheck, rejection))
			{
				for(size_t i=0; i<unverified.size(); ++i)
				{
					if(!confirm(unverified[i]))
					{
						return -1;
					}
				}
			}
			else
			{
				// Check them again one by one to keep the ones that fit
				std::string ids;
				for(size_t i=0; i<unverified.size(); ++i)
				{
					ids += uFormat("%s%d->%d", i>0?", ":"", unverified[i].from, unverified[i].to);
				}
				UWARN("%d loop closures (%s) valid individually but not together (%s), checking them again one by one.",
						(int)unverified.size(), ids.c_str(), rejection.c_str());
				std::vector<Candidate*> kept = checkOneByOne(toCheck);
				for(size_t i=0; i<kept.size(); ++i)
				{
					if(!confirm(*kept[i]))
					{
						return -1;
					}
				}
			}
			unverified.clear();
		}

		if(processState && !canceled)
		{
			std::string msg = uFormat("Iteration %d/%d: Detected %d total loop closures!", n+1, iterations, (int)addedLinks.size()/2);
			UINFO("%s", msg.c_str());
			if(!processState->callback(msg))
			{
				if(!keepLoopClosuresOnCancel)
				{
					return -1;
				}
				canceled = true;
			}
		}
		else if(canceled)
		{
			UWARN("Iteration %d/%d: Canceled, keeping the %d loop closures detected so far.", n+1, iterations, (int)loopClosuresAdded.size());
		}
		else
		{
			UINFO("Iteration %d/%d: Detected %d total loop closures!", n+1, iterations, (int)addedLinks.size()/2);
		}

		if(addedLinks.size() == 0)
		{
			break;
		}

		UINFO("Optimizing graph with new links (%d nodes, %d constraints)...",
				(int)poses.size(), (int)links.size());
		int fromId = optimizeFromGraphEnd_?poses.rbegin()->first:poses.begin()->first;
		std::map<int, Transform> optimizedPoses = optimizer->optimize(fromId, poses, links, 0);
		if(optimizedPoses.size() == 0)
		{
			UERROR("Optimization failed! Rejecting all loop closures...");
			loopClosuresAdded.clear();
			return -1;
		}
		// The loop closures were validated, but make sure the optimization
		// didn't converge to a wrong solution (e.g., a local minimum).
		std::string rejection = graph::checkMaxGraphErrors(optimizedPoses, links, optimizationMaxError_, optimizer->isRobust(), optimizer->isSlam2d());
		if(rejection.empty())
		{
			poses = optimizedPoses;
		}
		else
		{
			UWARN("Optimizing graph with new links: %s Keeping the poses of the last validation.", rejection.c_str());
		}
		UINFO("Optimizing graph with new links... done!");
	}
	UINFO("Total added %d loop closures.", (int)loopClosuresAdded.size());
	loopClosures = loopClosuresAdded;
	optimizedPosesOut = poses;
	return (int)loopClosuresAdded.size();
}

} // namespace rtabmap
