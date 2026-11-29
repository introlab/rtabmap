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

#ifndef CORELIB_SRC_LOOPCLOSURELOCALSEARCH_H_
#define CORELIB_SRC_LOOPCLOSURELOCALSEARCH_H_

// Not installed (private to rtabmap_core) for now: the API may change when the
// GUI (MainWindow, DatabaseViewer) uses it.

#include "rtabmap/core/rtabmap_core_export.h" // DLL export/import defines

#include <rtabmap/core/Link.h>
#include <rtabmap/core/Optimizer.h>
#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/RegistrationInfo.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/core/Transform.h>
#include <rtabmap/utilite/UMutex.h>
#include <opencv2/core/core.hpp>
#include <functional>
#include <list>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace rtabmap {

class ProgressState;

/**
 * @brief Detects more loop closures in an optimized graph by registering the
 *        nodes close to each other (see @ref Rtabmap::detectMoreLoopClosures()).
 *
 * The poses are clustered by radius and angle, then each candidate (pair of
 * nodes) is registered and, if the registration succeeds, validated by
 * optimizing the graph with it and checking its errors
 * (@ref Parameters::kRGBDOptimizeMaxError()). Candidates are processed in
 * parallel (OpenMP) in batches of independent candidates (no node in common).
 * The loop closures validated individually in the same batch are verified
 * together, and checked again one by one if they are not valid together, so
 * that the result is the same as the sequential detection.
 *
 * The nodes and the registration are provided by callbacks, so that it can be
 * used with any source of nodes (e.g., @ref Memory and its database).
 *
 * Not thread-safe: one detect() at a time (it is itself multi-threaded).
 */
class RTABMAP_CORE_EXPORT LoopClosureLocalSearch
{
public:
	// Which pairs of nodes are loop closure candidates
	struct CandidateOptions
	{
		float clusterRadiusMax = 1.0f; // m
		float clusterRadiusMin = 0.0f; // m
		float clusterAngle = float(CV_PI/6.0); // rad
		bool intraSession = true;
		bool interSession = true;
		int toFromMapId = -1; // only clusters with a node of this session (-1 = all)
		int fromNodeId = 0; // only clusters with a node in [fromNodeId,toNodeId] (0 = unbounded)
		int toNodeId = 0;
	};

	// Thread safety of the callbacks: with more than one thread, the node
	// loader and the registration are called from several threads at the same
	// time, unless the registration is done one at a time (registration
	// parameters not thread-safe, see Rtabmap::detectMoreLoopClosures()). The
	// information callback is always called from several threads. The
	// candidate filter is called from one thread. The data they use must not
	// be modified during detect().

	// Load a node, with the data required by the registration: its scan and
	// its visual features (words). Thread-safe (see above).
	typedef std::function<Signature(int id, bool withScan, bool withWords)> NodeLoaderCallback;
	// Register two nodes, return a null transform if it fails. Thread-safe
	// (see above).
	typedef std::function<Transform(Signature & from, Signature & to, const Transform & guess, RegistrationInfo * info)> RegistrationCallback;
	// Information matrix of a registration from its covariance. Thread-safe.
	typedef std::function<cv::Mat(const cv::Mat & covariance)> CustomInformationCallback;
	// Return true to keep the candidate (pair of nodes) before its registration.
	typedef std::function<bool(int from, int to)> CustomCandidateFilterCallback;

	/**
	 * @param parameters Graph optimization parameters (one optimizer is created
	 *        per thread), registration parameters (to know if registration can be
	 *        done in parallel and the data required), RGBD/ProximityBySpace,
	 *        RGBD/OptimizeFromGraphEnd and RGBD/OptimizeMaxError.
	 * @param threads Number of candidates processed in parallel (0 = all available threads).
	 * @param cacheSizeMB Size of the cache of the loaded nodes (0 = no cache).
	 */
	LoopClosureLocalSearch(
			const ParametersMap & parameters,
			const CandidateOptions & candidateOptions,
			const NodeLoaderCallback & nodeLoaderCallback,
			const RegistrationCallback & registrationCallback,
			int threads = 1,
			int cacheSizeMB = 0);

	// Optional: information matrix of the loop closures from the covariance of
	// their registration (default: covariance.inv()).
	void setCustomInformationCallback(const CustomInformationCallback & callback) {customInformationCallback_ = callback;}
	// Optional: filter the candidates before their registration (default: all
	// kept). Candidates rejected are logged as filtered "for <description>".
	void setCustomCandidateFilterCallback(const CustomCandidateFilterCallback & callback, const std::string & description) {customCandidateFilterCallback_ = callback; customCandidateFilterDescription_ = description;}

	/**
	 * @param poses The optimized graph.
	 * @param links The links of the graph.
	 * @param mapIds The nodes to check (session of each one). The other nodes of
	 *        the graph (e.g., intermediate nodes) are not checked.
	 * @param iterations Number of passes: each one clusters the poses optimized
	 *        with the loop closures found by the previous ones, until none are found.
	 * @param processState Progress messages and cancellation, can be null. When
	 *        canceled (@ref ProgressState::isCanceled() or its callback returning
	 *        false), the loop closures detected so far are verified together and
	 *        returned (see @ref canceled()): the caller decides to use them or not.
	 * @param loopClosures The loop closures detected (kUserClosure).
	 * @param optimizedPoses The graph optimized with them.
	 * @return The number of loop closures detected, or -1 if the optimization
	 *         failed or graph optimization is disabled (Optimizer/Iterations=0).
	 */
	int detect(
			const std::map<int, Transform> & poses,
			const std::multimap<int, Link> & links,
			const std::map<int, int> & mapIds,
			int iterations,
			const ProgressState * processState,
			std::list<Link> & loopClosures,
			std::map<int, Transform> & optimizedPoses);

	// If the last detect() was canceled (its results are the loop closures found before).
	bool canceled() const {return canceled_;}

private:
	// A loop closure candidate being processed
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
		std::vector<bool> unverifiedInGraph; // which unverified loop closures (unverified_) were in the validated graph
		bool processed = false;
		double loadingTime = 0.0;
		double registrationTime = 0.0;
		double optimizationTime = 0.0;
		int optimizationIterations = 0;
	};

	// A candidate not processed yet (only the ids, as there can be a lot of candidates)
	struct PendingCandidate
	{
		int from;
		int to;
		int clusterIndex;
	};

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
	};

	// For the progress messages (set by detect())
	struct ProgressInfo
	{
		int iteration = 0;
		int iterations = 0;
		int clusters = 0; // of the iteration
		int totalCandidates = 0; // of the iteration
	};

	// A batch of candidates processed in parallel (see processBatch())
	struct Batch
	{
		std::list<Candidate> candidates; // in progress or validated (stable references)
		std::set<int> nodes; // of the candidates in progress or validated
		int validating = 0; // registered, validating or validated
		int picked = 0; // candidates picked, including the ones released
		double loadingTime = 0.0;
		// Picking is done one at a time. If registration is not thread-safe,
		// loading and registration are done under the same lock.
		UMutex mutex;
	};

	// Optimize the graph with the new links from rootId and check its errors.
	// Return an empty string if accepted, otherwise the reason of the
	// rejection. The graph is not modified, so it can be called in parallel.
	std::string validateLinks(
			Optimizer * optimizer,
			int rootId,
			const std::vector<Link> & newLinks,
			std::map<int, Transform> & optimizedPoses,
			std::multimap<int, Link> & linksOut,
			int * iterationsDone = 0) const;
	Signature loadNode(int id);

	// Cluster the poses (optimized by the previous iterations) of the nodes to
	// check, and filter the clusters (pairs of nodes) with the options (session,
	// node range, intra/inter-session), then the custom candidate filter. Empty
	// if there are no clusters to check.
	std::multimap<int, int> findClusters() const;
	// The candidates of the clusters (in clusters order): not already linked,
	// nor checked.
	std::list<PendingCandidate> findCandidates(const std::multimap<int, int> & clusters) const;
	// Process a batch of candidates in parallel, then add the loop closures
	// that passed.
	void processBatch(const ProgressInfo & info);
	// Pick the next candidate and reserve its nodes (thread-safe). Return 0 if
	// no more candidates can be picked.
	Candidate * pickNext(Batch & batch);
	// Load, register and validate a candidate (in parallel).
	void processCandidate(Batch & batch, Candidate & candidate, Optimizer * optimizer);
	// Remove a candidate that failed (missing data or registration) from the
	// batch, and free its nodes for the next ones (thread-safe).
	void releaseCandidate(Batch & batch, const Candidate * c);
	// Sort the candidates of the batch: confirm the loop closures verified, add
	// the ones that passed, check again the ones that may have failed because
	// of others.
	void resolveBatch(const ProgressInfo & info, Batch & batch, int & passedCount, int & recheckCount);
	// Validate together the loop closures not verified yet (end of iteration).
	void verifyUnverified(const ProgressInfo & info);

	// Add the loop closure to the results. The progress callback returning
	// false cancels the detection.
	void confirm(const ProgressInfo & info, const Candidate & c);
	// Remove an unverified loop closure from the graph
	void removeLink(const Candidate & c);
	// Validate together loop closures already in the graph. Loop
	// closures not in the same connected graph are optimized separately.
	// Single-threaded: used only when needed.
	bool jointValidation(const std::vector<Candidate*> & toCheck, std::string & rejection);
	// Loop closures valid individually but not together: check them again
	// one by one (in clusters order), each one against the graph with the
	// ones kept before it, to keep the ones that fit. Return the ones kept
	// (back in the graph), the others are removed from the graph.
	std::vector<Candidate*> checkOneByOne(std::vector<Candidate*> toCheck);

	ParametersMap parameters_;
	CandidateOptions candidateOptions_;
	int cacheSizeMB_;
	NodeLoaderCallback nodeLoaderCallback_;
	RegistrationCallback registrationCallback_;
	CustomInformationCallback customInformationCallback_;
	CustomCandidateFilterCallback customCandidateFilterCallback_;
	std::string customCandidateFilterDescription_;
	bool proximityBySpace_;
	bool optimizeFromGraphEnd_;
	float optimizationMaxError_;

	// Set in the constructor
	int threads_;
	bool visualFeaturesRequired_;
	bool scanRequired_;
	bool parallelRegistration_;
	std::vector<std::unique_ptr<Optimizer> > optimizers_; // one per thread

	// Detection state
	const ProgressState * processState_;
	std::map<int, Transform> poses_; // current optimized graph
	std::multimap<int, Link> links_; // with the loop closures added
	std::map<int, int> mapIds_;
	std::map<int, int> sessionRoots_; // first node of each session (root of the validations)
	std::list<Link> loopClosuresAdded_;
	std::multimap<int, int> checkedLoopClosures_;
	NodeCache nodeCache_;
	bool canceled_;


	// Iteration state
	std::list<PendingCandidate> pending_; // in clusters order
	std::set<int> addedLinks_; // only one loop closure per node per iteration
	// Loop closures added to the graph that passed their validation, but
	// not yet validated together with the others of their batch.
	std::vector<Candidate> unverified_;
};

} // namespace rtabmap

#endif /* CORELIB_SRC_LOOPCLOSURELOCALSEARCH_H_ */
