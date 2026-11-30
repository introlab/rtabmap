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

#include "rtabmap/core/Graph.h"
#include "rtabmap/core/Registration.h"
#include "rtabmap/core/ProgressState.h"
#include <rtabmap/utilite/ULogger.h>
#include <rtabmap/utilite/UTimer.h>
#include <rtabmap/utilite/UConversion.h>
#include <rtabmap/utilite/UStl.h>
#include <algorithm>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace rtabmap {

LoopClosureLocalSearch::LoopClosureLocalSearch(
		const ParametersMap & parameters,
		const CandidateOptions & candidateOptions,
		const NodeLoaderCallback & nodeLoaderCallback,
		const RegistrationCallback & registrationCallback,
		int threads,
		int cacheSizeMB) :
	parameters_(parameters),
	candidateOptions_(candidateOptions),
	cacheSizeMB_(cacheSizeMB),
	nodeLoaderCallback_(nodeLoaderCallback),
	registrationCallback_(registrationCallback),
	customInformationCallback_([](const cv::Mat & covariance) {return cv::Mat(covariance.inv());}),
	proximityBySpace_(Parameters::defaultRGBDProximityBySpace()),
	optimizeFromGraphEnd_(Parameters::defaultRGBDOptimizeFromGraphEnd()),
	optimizationMaxError_(Parameters::defaultRGBDOptimizeMaxError())
{
	UASSERT(nodeLoaderCallback_);
	UASSERT(registrationCallback_);
	processState_ = 0;
	canceled_ = false;
	Parameters::parse(parameters_, Parameters::kRGBDProximityBySpace(), proximityBySpace_);
	Parameters::parse(parameters_, Parameters::kRGBDOptimizeFromGraphEnd(), optimizeFromGraphEnd_);
	Parameters::parse(parameters_, Parameters::kRGBDOptimizeMaxError(), optimizationMaxError_);

	// Candidates are processed in batches of "threads" independent clusters
	// (no node in common): each one is registered and validated in parallel
	// against the graph as it was at the beginning of the batch.
	threads_ = threads;
#ifdef _OPENMP
	if(threads_ <= 0)
	{
		threads_ = omp_get_max_threads();
	}
#else
	if(threads_ > 1)
	{
		UWARN("RTAB-Map is not built with OpenMP support, detecting more loop closures with 1 thread instead of %d.", threads_);
	}
	threads_ = 1;
#endif
	threads_ = std::max(threads_, 1);

	// Registration is done in parallel with the single registration object of
	// Memory, which is safe only when the features and scans are already in
	// the nodes (not re-extracted, not loaded from the database during
	// registration) and the pipeline doesn't use non thread-safe resources.
	bool reextractFeatures = Parameters::defaultRGBDLoopClosureReextractFeatures();
	bool localBundle = Parameters::defaultRGBDLocalBundleOnLoopClosure();
	int nnType = Parameters::defaultVisCorNNType();
	Parameters::parse(parameters_, Parameters::kRGBDLoopClosureReextractFeatures(), reextractFeatures);
	Parameters::parse(parameters_, Parameters::kRGBDLocalBundleOnLoopClosure(), localBundle);
	Parameters::parse(parameters_, Parameters::kVisCorNNType(), nnType);
	// Data required by the registration approach (like in Memory::computeTransform())
	{
		std::unique_ptr<Registration> registration(Registration::create(parameters_));
		// Without re-extraction, visual registration can only work with the
		// features saved in the nodes. They are also required without guess
		// (RGBD/ProximityBySpace=false).
		visualFeaturesRequired_ = !reextractFeatures && (registration->isImageRequired() || !proximityBySpace_);
		// ICP cannot work without scans
		scanRequired_ = registration->isScanRequired();
	}
	parallelRegistration_ = threads_ > 1;
	if(threads_ > 1)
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
			parallelRegistration_ = false;
			UWARN("Registrations of the loop closure candidates are done one at a time "
				  "(only the graph optimizations are done in parallel) because %s.", reason.c_str());
		}
	}

	// One optimizer per thread, the first one is also used outside the parallel parts of detect()
	for(int k=0; k<threads_; ++k)
	{
		optimizers_.emplace_back(Optimizer::create(parameters_));
	}
}

int LoopClosureLocalSearch::detect(
		const std::map<int, Transform> & poses,
		const std::multimap<int, Link> & links,
		const std::map<int, int> & mapIds,
		int iterations,
		const ProgressState * processState,
		std::list<Link> & loopClosures,
		std::map<int, Transform> & optimizedPoses)
{
	UASSERT(iterations>0);
	ProgressInfo info;
	info.iterations = iterations;

	processState_ = processState;
	poses_ = poses;
	links_ = links;
	mapIds_ = mapIds;
	loopClosuresAdded_.clear();
	checkedLoopClosures_.clear();
	canceled_ = false;
	// Root of the validations: first node of the session of the loop closure
	sessionRoots_.clear();
	for(std::map<int, int>::const_iterator iter=mapIds_.begin(); iter!=mapIds_.end(); ++iter)
	{
		if(poses_.find(iter->first) != poses_.end())
		{
			sessionRoots_.insert(std::make_pair(iter->second, iter->first)); // ids in order: keeps the first one
		}
	}

	UINFO("Detecting more loop closures with %d thread(s) (parallel registration=%s)", threads_, parallelRegistration_?"true":"false");

	Optimizer * optimizer = optimizers_[0].get();
	if(optimizer->iterations() <= 0)
	{
		UERROR("Cannot detect more loop closures if graph optimization iterations = 0");
		return -1;
	}

	nodeCache_.nodes.clear();
	nodeCache_.lru.clear();
	nodeCache_.bytes = 0;
	nodeCache_.hits = 0;
	nodeCache_.misses = 0;
	nodeCache_.maxBytes = cacheSizeMB_>0?size_t(cacheSizeMB_)*1024*1024:0;

	for(info.iteration=0; info.iteration<info.iterations && !canceled_; ++info.iteration)
	{
		const int n = info.iteration;
		UINFO("Iteration %d/%d: clustering poses... (radius=%f m angle=%f rad)",
				n+1, info.iterations, candidateOptions_.clusterRadiusMax, candidateOptions_.clusterAngle);
		std::multimap<int, int> clusters = findClusters();
		if(clusters.empty())
		{
			break;
		}
		info.clusters = (int)clusters.size();
		pending_ = findCandidates(clusters);

		addedLinks_.clear();
		unverified_.clear();
		info.totalCandidates = (int)pending_.size();
		UINFO("Iteration %d/%d: %d loop closure candidates to check (%d clusters).", n+1, info.iterations, info.totalCandidates, info.clusters);
		while(!pending_.empty() && !canceled_)
		{
			if(processState_ && processState_->isCanceled())
			{
				canceled_ = true;
				break;
			}
			processBatch(info);
		}

		// Validate together the loop closures not verified yet (also when
		// canceled, so that the loop closures returned are valid together)
		verifyUnverified(info);

		if(processState_ && !canceled_)
		{
			std::string msg = uFormat("Iteration %d/%d: Detected %d total loop closures!", n+1, info.iterations, (int)addedLinks_.size()/2);
			UINFO("%s", msg.c_str());
			if(!processState_->callback(msg))
			{
				canceled_ = true;
			}
		}
		else if(canceled_)
		{
			UWARN("Iteration %d/%d: Canceled, keeping the %d loop closures detected so far.", n+1, info.iterations, (int)loopClosuresAdded_.size());
		}
		else
		{
			UINFO("Iteration %d/%d: Detected %d total loop closures!", n+1, info.iterations, (int)addedLinks_.size()/2);
		}

		if(addedLinks_.size() == 0)
		{
			break;
		}

		UINFO("Optimizing graph with new links (%d nodes, %d constraints)...",
				(int)poses_.size(), (int)links_.size());
		int fromId = optimizeFromGraphEnd_?poses_.rbegin()->first:poses_.begin()->first;
		std::map<int, Transform> optimizedPoses = optimizer->optimize(fromId, poses_, links_, 0);
		if(optimizedPoses.size() == 0)
		{
			UERROR("Optimization failed! Rejecting all loop closures...");
			loopClosuresAdded_.clear();
			return -1;
		}
		// The loop closures were validated, but make sure the optimization
		// didn't converge to a wrong solution (e.g., a local minimum).
		std::string rejection = graph::checkMaxGraphErrors(optimizedPoses, links_, optimizationMaxError_, optimizer->isRobust(), optimizer->isSlam2d());
		if(rejection.empty())
		{
			poses_ = optimizedPoses;
		}
		else
		{
			UWARN("Optimizing graph with new links: %s Keeping the poses of the last validation.", rejection.c_str());
		}
		UINFO("Optimizing graph with new links... done!");
	}
	UINFO("Total added %d loop closures.", (int)loopClosuresAdded_.size());
	loopClosures = loopClosuresAdded_;
	optimizedPoses = poses_;
	return (int)loopClosuresAdded_.size();
}

std::string LoopClosureLocalSearch::validateLinks(
		Optimizer * optimizer,
		int rootId,
		const std::vector<Link> & newLinks,
		std::map<int, Transform> & optimizedPoses,
		std::multimap<int, Link> & linksOut,
		int * iterationsDone) const
{
	std::multimap<int, Link> linksIn = links_;
	for(size_t k=0; k<newLinks.size(); ++k)
	{
		linksIn.insert(std::make_pair(newLinks[k].from(), newLinks[k]));
	}
	UASSERT(poses_.find(rootId) != poses_.end());
	optimizedPoses.clear();
	linksOut.clear();
	optimizer->getConnectedGraph(rootId, poses_, linksIn, optimizedPoses, linksOut);
	UASSERT(optimizedPoses.find(rootId) != optimizedPoses.end());
	// getConnectedGraph() recomputes the poses by chaining the links from
	// the root. Start instead from the current optimized graph, so that
	// the optimization only has to absorb the new links: it converges in
	// a few iterations and doesn't fall in a local minimum that the
	// chained poses could lead to on large graphs.
	for(std::map<int, Transform>::iterator iter=optimizedPoses.begin(); iter!=optimizedPoses.end(); ++iter)
	{
		std::map<int, Transform>::const_iterator jter = poses_.find(iter->first);
		if(jter != poses_.end())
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
}

Signature LoopClosureLocalSearch::loadNode(int id)
{
	if(nodeCache_.maxBytes > 0)
	{
		UScopeMutex lock(nodeCache_.mutex);
		std::map<int, NodeCache::Entry>::iterator iter = nodeCache_.nodes.find(id);
		if(iter != nodeCache_.nodes.end())
		{
			nodeCache_.lru.splice(nodeCache_.lru.begin(), nodeCache_.lru, iter->second.lruIter);
			++nodeCache_.hits;
			return iter->second.node; // shares the data (not modified by the registration)
		}
	}
	Signature node = nodeLoaderCallback_(id, scanRequired_, visualFeaturesRequired_);
	if(nodeCache_.maxBytes > 0)
	{
		size_t bytes = node.getMemoryUsed();
		UScopeMutex lock(nodeCache_.mutex);
		++nodeCache_.misses;
		if(nodeCache_.nodes.find(id) == nodeCache_.nodes.end()) // not loaded by another thread meanwhile
		{
			nodeCache_.lru.push_front(id);
			NodeCache::Entry entry = {node, bytes, nodeCache_.lru.begin()};
			nodeCache_.nodes.insert(std::make_pair(id, entry));
			nodeCache_.bytes += bytes;
			while(nodeCache_.bytes > nodeCache_.maxBytes && nodeCache_.lru.size() > 1)
			{
				std::map<int, NodeCache::Entry>::iterator oldest = nodeCache_.nodes.find(nodeCache_.lru.back());
				nodeCache_.bytes -= oldest->second.bytes;
				nodeCache_.nodes.erase(oldest);
				nodeCache_.lru.pop_back();
			}
		}
	}
	return node;
}

std::multimap<int, int> LoopClosureLocalSearch::findClusters() const
{
	// Cluster the poses of the nodes to check, as optimized by the previous iterations
	std::map<int, Transform> posesToCheck;
	for(std::map<int, int>::const_iterator iter=mapIds_.begin(); iter!=mapIds_.end(); ++iter)
	{
		std::map<int, Transform>::const_iterator jter = poses_.find(iter->first);
		if(jter != poses_.end())
		{
			posesToCheck.insert(*jter);
		}
	}
	std::multimap<int, int> clusters = graph::radiusPosesClustering(
			posesToCheck,
			candidateOptions_.clusterRadiusMax,
			candidateOptions_.clusterAngle);

	UINFO("Clustering poses... found %ld clusters.", clusters.size());

	if(candidateOptions_.toFromMapId >=0)
	{
		size_t clustersBefore = clusters.size();
		for(std::multimap<int, int>::iterator iter=clusters.begin(); iter!=clusters.end();)
		{
			int mapId = uValue(mapIds_, iter->first, 0);
			if(mapId != candidateOptions_.toFromMapId)
			{
				iter = clusters.erase(iter);
			}
			else {
				++iter;
			}
		}
		UINFO("Filtered %ld/%ld clusters for map session %d (%ld left).", clustersBefore-clusters.size(), clustersBefore, candidateOptions_.toFromMapId, clusters.size());
		if(clusters.empty())
		{
			UERROR("No clusters belong to mapId %d, aborting.", candidateOptions_.toFromMapId);
			return std::multimap<int, int>();
		}
	}

	if(candidateOptions_.fromNodeId > 0 || candidateOptions_.toNodeId > 0)
	{
		// Clusters are symmetric (a->b and b->a), so filtering on the first
		// node keeps the pairs with at least one node in the range.
		size_t clustersBefore = clusters.size();
		for(std::multimap<int, int>::iterator iter=clusters.begin(); iter!=clusters.end();)
		{
			if((candidateOptions_.fromNodeId > 0 && iter->first < candidateOptions_.fromNodeId) ||
			   (candidateOptions_.toNodeId > 0 && iter->first > candidateOptions_.toNodeId))
			{
				iter = clusters.erase(iter);
			}
			else
			{
				++iter;
			}
		}
		UINFO("Filtered %ld/%ld clusters outside node range [%d,%d] (%ld left).", clustersBefore-clusters.size(), clustersBefore, candidateOptions_.fromNodeId, candidateOptions_.toNodeId, clusters.size());
		if(clusters.empty())
		{
			UWARN("No clusters with nodes in range [%d,%d] (0=unbounded), aborting.", candidateOptions_.fromNodeId, candidateOptions_.toNodeId);
			return std::multimap<int, int>();
		}
	}

	if(!candidateOptions_.intraSession || !candidateOptions_.interSession)
	{
		// Before the custom filter, which can be costly
		size_t clustersBefore = clusters.size();
		for(std::multimap<int, int>::iterator iter=clusters.begin(); iter!=clusters.end();)
		{
			bool sameSession = uValue(mapIds_, iter->first, 0) == uValue(mapIds_, iter->second, 0);
			if((sameSession && !candidateOptions_.intraSession) || (!sameSession && !candidateOptions_.interSession))
			{
				iter = clusters.erase(iter);
			}
			else
			{
				++iter;
			}
		}
		UINFO("Filtered %ld/%ld clusters for %s-session loop closures only (%ld left).",
			clustersBefore-clusters.size(), clustersBefore, candidateOptions_.intraSession?"intra":"inter", clusters.size());
	}

	if(customCandidateFilterCallback_)
	{
		// The custom filter can be long (e.g., a graph search per cluster)
		UINFO("Filtering %ld clusters for %s...", clusters.size(), customCandidateFilterDescription_.c_str());
		size_t clustersBefore = clusters.size();
		for(std::multimap<int, int>::iterator iter=clusters.begin(); iter!=clusters.end();)
		{
			if(!customCandidateFilterCallback_(iter->first, iter->second))
			{
				iter = clusters.erase(iter);
			}
			else
			{
				++iter;
			}
		}
		UINFO("Filtered %ld/%ld clusters for %s (%ld left).",
			clustersBefore-clusters.size(), clustersBefore, customCandidateFilterDescription_.c_str(), clusters.size());
	}

	return clusters;
}

std::list<LoopClosureLocalSearch::PendingCandidate> LoopClosureLocalSearch::findCandidates(const std::multimap<int, int> & clusters) const
{
	// Candidates in clusters order
	std::list<PendingCandidate> candidates;
	int i=0;
	std::set<std::pair<int, int> > added;
	for(std::multimap<int, int>::const_iterator iter=clusters.begin(); iter!= clusters.end(); ++iter, ++i)
	{
		int from = std::min(iter->first, iter->second);
		int to = std::max(iter->first, iter->second);

		if(added.find(std::make_pair(from, to)) == added.end() &&
		   rtabmap::graph::findLink(links_, from, to) == links_.end())
		{
			bool alreadyChecked = false;
			for(std::multimap<int, int>::const_iterator jter = checkedLoopClosures_.lower_bound(from);
				!alreadyChecked && jter!=checkedLoopClosures_.end() && jter->first == from;
				++jter)
			{
				alreadyChecked = to == jter->second;
			}
			if(!alreadyChecked)
			{
				added.insert(std::make_pair(from, to));
				PendingCandidate candidate = {from, to, i};
				candidates.push_back(candidate);
			}
		}
	}
	return candidates;
}

void LoopClosureLocalSearch::processBatch(const ProgressInfo & info)
{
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
	Batch batch;
	UTimer batchTimer;

#ifdef _OPENMP
	#pragma omp parallel num_threads(threads_)
#endif
	{
		int k = 0; // one optimizer per thread
#ifdef _OPENMP
		k = omp_get_thread_num();
#endif
		UASSERT(k < (int)optimizers_.size());
		while(true)
		{
			Candidate * c = pickNext(batch);
			if(c == 0)
			{
				break;
			}
			processCandidate(batch, *c, optimizers_[k].get());
		}
	}

	double batchProcessingTime = batchTimer.ticks();
	for(std::list<Candidate>::iterator iter=batch.candidates.begin(); iter!=batch.candidates.end(); ++iter)
	{
		batch.loadingTime += iter->loadingTime; // the failed ones are already counted
	}
	int passedCount = 0;
	int recheckCount = 0;
	resolveBatch(info, batch, passedCount, recheckCount);

	if(batch.picked > 0) // the last candidates can all be dropped when picking them (no batch)
	{
		int percent = info.totalCandidates>0?(100*(info.totalCandidates - (int)pending_.size()))/info.totalCandidates:100;
		UINFO("Iteration %d/%d: batch of %d candidates (%d validated), %d%% done (%d/%d candidates), %d loop closures found so far: "
				"loading=%fs, loading+registration+validation=%fs, joint optimization=%fs, passed=%d, unverified=%d, rechecked=%d%s",
				info.iteration+1, info.iterations, batch.picked, batch.validating,
				percent, info.totalCandidates - (int)pending_.size(), info.totalCandidates, (int)loopClosuresAdded_.size(),
				batch.loadingTime, batchProcessingTime, batchTimer.ticks(), passedCount, (int)unverified_.size(), recheckCount,
				nodeCache_.maxBytes>0?uFormat(", node cache: %d nodes, %d MB, hits=%d misses=%d",
						(int)nodeCache_.nodes.size(), int(nodeCache_.bytes/(1024*1024)), nodeCache_.hits, nodeCache_.misses).c_str():"");
	}
}

LoopClosureLocalSearch::Candidate * LoopClosureLocalSearch::pickNext(Batch & batch)
{
	UScopeMutex lock(batch.mutex);
	while(batch.validating < threads_ &&
		  !(processState_ && processState_->isCanceled()))
	{
		std::list<PendingCandidate>::iterator iter=pending_.begin();
		for(; iter!=pending_.end(); ++iter)
		{
			if(addedLinks_.find(iter->from) != addedLinks_.end() ||
			   addedLinks_.find(iter->to) != addedLinks_.end())
			{
				break; // will be removed below
			}
			if(batch.nodes.find(iter->from) == batch.nodes.end() &&
			   batch.nodes.find(iter->to) == batch.nodes.end())
			{
				break; // independent of the candidates in progress
			}
			// else depends on a candidate in progress, keep it for later
		}
		if(iter == pending_.end())
		{
			return 0;
		}
		PendingCandidate candidate = *iter;
		pending_.erase(iter);
		if(addedLinks_.find(candidate.from) != addedLinks_.end() ||
		   addedLinks_.find(candidate.to) != addedLinks_.end())
		{
			continue; // only one loop closure per node per iteration
		}
		// Reverify if in the bounds with the current optimized graph
		Transform delta = poses_.at(candidate.from).inverse() * poses_.at(candidate.to);
		if(delta.getNorm() >= candidateOptions_.clusterRadiusMax ||
		   delta.getNorm() < candidateOptions_.clusterRadiusMin)
		{
			continue;
		}

		checkedLoopClosures_.insert(std::make_pair(candidate.from, candidate.to));
		++batch.picked;
		batch.candidates.push_back(Candidate());
		Candidate & c = batch.candidates.back();
		c.from = candidate.from;
		c.to = candidate.to;
		c.clusterIndex = candidate.clusterIndex;
		batch.nodes.insert(c.from);
		batch.nodes.insert(c.to);
		return &c;
	}
	return 0;
}

void LoopClosureLocalSearch::releaseCandidate(Batch & batch, const Candidate * c)
{
	UScopeMutex lock(batch.mutex);
	batch.nodes.erase(c->from);
	batch.nodes.erase(c->to);
	batch.loadingTime += c->loadingTime;
	// Most registrations fail, a batch would keep many of them otherwise
	batch.candidates.remove_if([c](const Candidate & other) {return &other == c;});
}

void LoopClosureLocalSearch::processCandidate(Batch & batch, Candidate & candidate, Optimizer * optimizer)
{
	Candidate * c = &candidate;
	// Load the nodes. The node loader is only reading here (and the
	// database driver serializes its own accesses), so it is done in
	// parallel, unless registration is not thread-safe.
	UTimer timer;
	if(parallelRegistration_)
	{
		c->fromS = loadNode(c->from);
		c->toS = loadNode(c->to);
	}
	else
	{
		UScopeMutex lock(batch.mutex);
		c->fromS = loadNode(c->from);
		c->toS = loadNode(c->to);
	}
	c->loadingTime = timer.ticks();
	UASSERT(c->fromS.getWeight()>=0);
	UASSERT(c->toS.getWeight()>=0);
	bool skip = false;
	if(visualFeaturesRequired_ &&
	   (c->fromS.getWordsKpts().empty() || c->fromS.getWordsDescriptors().empty() ||
		c->toS.getWordsKpts().empty() || c->toS.getWordsDescriptors().empty()))
	{
		UDEBUG("Skipping %d->%d, nodes without features (features are not re-extracted)", c->from, c->to);
		skip = true;
	}
	else if(scanRequired_ &&
	   (c->fromS.sensorData().laserScanCompressed().isEmpty() ||
		c->toS.sensorData().laserScanCompressed().isEmpty()))
	{
		UDEBUG("Skipping %d->%d, nodes without scan (required by the registration)", c->from, c->to);
		skip = true;
	}
	if(skip)
	{
		releaseCandidate(batch, c);
		return;
	}
	if(proximityBySpace_)
	{
		c->guess = poses_.at(c->from).inverse() * poses_.at(c->to);
	}
	// use first node of the map containing from
	c->rootId = uValue(sessionRoots_, c->fromS.mapId(), c->from);

	if(parallelRegistration_)
	{
		c->t = registrationCallback_(c->fromS, c->toS, c->guess, &c->info);
	}
	else
	{
		UScopeMutex lock(batch.mutex);
		c->t = registrationCallback_(c->fromS, c->toS, c->guess, &c->info);
	}
	c->registrationTime = timer.ticks();
	// The nodes are not needed anymore: free them now
	c->fromS = Signature();
	c->toS = Signature();
	if(c->t.isNull())
	{
		// doesn't change the graph, free its nodes for the next candidates
		releaseCandidate(batch, c);
		return;
	}
	{
		UScopeMutex lock(batch.mutex);
		++batch.validating;
	}
	c->link = Link(c->from, c->to, Link::kUserClosure, c->t, customInformationCallback_(c->info.covariance));
	std::multimap<int, Link> linksOut;
	c->rejection = validateLinks(optimizer, c->rootId, std::vector<Link>(1, c->link), c->optimizedPoses, linksOut, &c->optimizationIterations);
	UASSERT(graph::findLink(linksOut, c->from, c->to) != linksOut.end());
	// unverified loop closures that were in the validated graph
	c->unverifiedInGraph.resize(unverified_.size());
	for(size_t i=0; i<unverified_.size(); ++i)
	{
		c->unverifiedInGraph[i] = graph::findLink(linksOut, unverified_[i].from, unverified_[i].to) != linksOut.end();
	}
	c->optimizationTime = timer.ticks();
	c->processed = true;
}

void LoopClosureLocalSearch::resolveBatch(const ProgressInfo & info, Batch & batch, int & passedCount, int & recheckCount)
{
	std::vector<Candidate*> passed;
	std::vector<Candidate*> failed;
	for(std::list<Candidate>::iterator iter=batch.candidates.begin(); iter!=batch.candidates.end(); ++iter)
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
	std::vector<bool> verified(unverified_.size(), false);
	for(size_t k=0; k<passed.size(); ++k)
	{
		for(size_t i=0; i<unverified_.size(); ++i)
		{
			verified[i] = verified[i] || passed[k]->unverifiedInGraph[i];
		}
	}

	// A validation that failed with unverified loop closures in its
	// graph is ambiguous: the candidate may be wrong, or the unverified
	// loop closures together. Validate them together to know.
	std::vector<Candidate*> ambiguous;
	std::vector<Candidate*> recheck;
	{
		std::vector<bool> isAmbiguous(unverified_.size(), false);
		for(size_t k=0; k<failed.size(); ++k)
		{
			bool hasUnverifiedInGraph = false;
			for(size_t i=0; i<unverified_.size(); ++i)
			{
				if(failed[k]->unverifiedInGraph[i] && !verified[i])
				{
					isAmbiguous[i] = true;
					hasUnverifiedInGraph = true;
				}
			}
			if(hasUnverifiedInGraph)
			{
				recheck.push_back(failed[k]);
			}
		}
		for(size_t i=0; i<unverified_.size(); ++i)
		{
			if(isAmbiguous[i])
			{
				ambiguous.push_back(&unverified_[i]);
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
				verified[ambiguous[k] - &unverified_[0]] = true;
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
					verified[ambiguous[k] - &unverified_[0]] = true;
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
		for(std::multimap<int, int>::iterator jter = checkedLoopClosures_.lower_bound(c.from);
			jter!=checkedLoopClosures_.end() && jter->first == c.from;
			++jter)
		{
			if(jter->second == c.to)
			{
				checkedLoopClosures_.erase(jter);
				break;
			}
		}
		PendingCandidate reset = {c.from, c.to, c.clusterIndex};
		pending_.push_front(reset);
	}

	// Confirm the verified loop closures, remove them and the rejected
	// ones from the unverified list.
	{
		std::vector<Candidate> stillUnverified;
		for(size_t i=0; i<unverified_.size(); ++i)
		{
			if(verified[i])
			{
				confirm(info, unverified_[i]);
			}
			else if(rejectedUnverified.find(std::make_pair(unverified_[i].from, unverified_[i].to)) == rejectedUnverified.end())
			{
				stillUnverified.push_back(unverified_[i]);
			}
		}
		unverified_ = stillUnverified;
	}

	// Add the loop closures that passed in this batch. A single one is
	// already verified by its own validation (with all the other loop
	// closures in its graph). Multiple ones have not been validated
	// together yet: they will be with the next validations including
	// them, or explicitly if needed.
	for(size_t k=0; k<passed.size(); ++k)
	{
		Candidate & c = *passed[k];
		addedLinks_.insert(c.from);
		addedLinks_.insert(c.to);
		links_.insert(std::make_pair(c.from, c.link));
		uInsert(poses_, c.optimizedPoses);
		if(passed.size() == 1)
		{
			confirm(info, c);
		}
		else
		{
			unverified_.push_back(c);
			unverified_.back().optimizedPoses.clear(); // free memory
		}
	}
	passedCount = (int)passed.size();
	recheckCount = (int)recheck.size();
}

void LoopClosureLocalSearch::verifyUnverified(const ProgressInfo & info)
{
	if(unverified_.empty())
	{
		return;
	}
	std::vector<Candidate*> toCheck;
	for(size_t i=0; i<unverified_.size(); ++i)
	{
		toCheck.push_back(&unverified_[i]);
	}
	std::string rejection;
	if(jointValidation(toCheck, rejection))
	{
		for(size_t i=0; i<unverified_.size(); ++i)
		{
			confirm(info, unverified_[i]);
		}
	}
	else
	{
		// Check them again one by one to keep the ones that fit
		std::string ids;
		for(size_t i=0; i<unverified_.size(); ++i)
		{
			ids += uFormat("%s%d->%d", i>0?", ":"", unverified_[i].from, unverified_[i].to);
		}
		UWARN("%d loop closures (%s) valid individually but not together (%s), checking them again one by one.",
				(int)unverified_.size(), ids.c_str(), rejection.c_str());
		std::vector<Candidate*> kept = checkOneByOne(toCheck);
		for(size_t i=0; i<kept.size(); ++i)
		{
			confirm(info, *kept[i]);
		}
	}
	unverified_.clear();
}

void LoopClosureLocalSearch::confirm(const ProgressInfo & info, const Candidate & c)
{
	loopClosuresAdded_.push_back(c.link);
	int percent = info.totalCandidates>0?(100*(info.totalCandidates - (int)pending_.size()))/info.totalCandidates:100;
	std::string msg = uFormat("Iteration %d/%d: Added loop closure %d->%d! (cluster %d/%d, %d%% of candidates done, registration=%fs, optimization=%fs, %d iterations)",
			info.iteration+1, info.iterations, c.from, c.to, c.clusterIndex+1, info.clusters, percent, c.registrationTime, c.optimizationTime, c.optimizationIterations);
	UINFO("%s", msg.c_str());
	if(processState_ && !canceled_ && !processState_->callback(msg))
	{
		// keep the other loop closures, they are already validated
		canceled_ = true;
	}
}

void LoopClosureLocalSearch::removeLink(const Candidate & c)
{
	for(std::multimap<int, Link>::iterator iter=links_.lower_bound(c.from); iter!=links_.end() && iter->first == c.from; ++iter)
	{
		if(iter->second.to() == c.to && iter->second.type() == Link::kUserClosure)
		{
			links_.erase(iter);
			break;
		}
	}
	addedLinks_.erase(c.from);
	addedLinks_.erase(c.to);
}

bool LoopClosureLocalSearch::jointValidation(const std::vector<Candidate*> & toCheck, std::string & rejection)
{
	std::map<int, Transform> jointPoses;
	std::list<Candidate*> remaining(toCheck.begin(), toCheck.end());
	UTimer timer;
	while(!remaining.empty() && rejection.empty())
	{
		std::map<int, Transform> optimizedPoses;
		std::multimap<int, Link> linksOut;
		rejection = validateLinks(optimizers_[0].get(), remaining.front()->rootId, std::vector<Link>(), optimizedPoses, linksOut);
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
		uInsert(poses_, jointPoses);
	}
	return rejection.empty();
}

std::vector<LoopClosureLocalSearch::Candidate*> LoopClosureLocalSearch::checkOneByOne(std::vector<Candidate*> toCheck)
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
		std::string rejection = validateLinks(optimizers_[0].get(), c.rootId, std::vector<Link>(1, c.link), optimizedPoses, linksOut);
		if(rejection.empty())
		{
			links_.insert(std::make_pair(c.from, c.link));
			addedLinks_.insert(c.from);
			addedLinks_.insert(c.to);
			uInsert(poses_, optimizedPoses);
			kept.push_back(&c);
		}
		else
		{
			UWARN("Rejecting edge %d->%d (checked again alone after being rejected with others) because %s",
					c.from, c.to, rejection.c_str());
		}
	}
	return kept;
}

} // namespace rtabmap
