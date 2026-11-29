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
#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/Transform.h>
#include <opencv2/core/core.hpp>
#include <functional>
#include <list>
#include <map>
#include <string>

namespace rtabmap {

class ProgressState;
class RegistrationInfo;
class Signature;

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
 */
class RTABMAP_CORE_EXPORT LoopClosureLocalSearch
{
public:
	struct Options
	{
		float clusterRadiusMax = 1.0f; // m
		float clusterRadiusMin = 0.0f; // m
		float clusterAngle = float(CV_PI/6.0); // rad
		int iterations = 1;
		bool intraSession = true;
		bool interSession = true;
		int toFromMapId = -1; // only clusters with a node of this session (-1 = all)
		int fromNodeId = 0; // only clusters with a node in [fromNodeId,toNodeId] (0 = unbounded)
		int toNodeId = 0;
		bool keepLoopClosuresOnCancel = false;
		int threads = 1; // 0 = all available threads
		int cacheSizeMB = 0; // cache of the loaded nodes (0 = no cache)
	};

	// Load a node (with its features and scan, required by the registration).
	typedef std::function<Signature(int id)> NodeLoader;
	// Register two nodes, return a null transform if it fails.
	typedef std::function<Transform(Signature & from, Signature & to, const Transform & guess, RegistrationInfo * info)> Registration;
	// Information matrix of a registration from its covariance.
	typedef std::function<cv::Mat(const cv::Mat & covariance)> InformationFromCovariance;
	// Return true to keep the candidate (pair of nodes) before its registration.
	typedef std::function<bool(int from, int to)> CandidateFilter;

	/**
	 * @param parameters Graph optimization parameters (one optimizer is created
	 *        per thread), registration parameters (to know if registration can be
	 *        done in parallel and the data required), RGBD/ProximityBySpace,
	 *        RGBD/OptimizeFromGraphEnd and RGBD/OptimizeMaxError.
	 */
	LoopClosureLocalSearch(
			const ParametersMap & parameters,
			const Options & options,
			const NodeLoader & nodeLoader,
			const Registration & registration);

	// Default: covariance.inv()
	void setInformationFromCovariance(const InformationFromCovariance & function) {informationFromCovariance_ = function;}
	// Candidates rejected by the filter are logged as filtered "for <description>".
	void setCandidateFilter(const CandidateFilter & filter, const std::string & description) {candidateFilter_ = filter; candidateFilterDescription_ = description;}

	/**
	 * @param poses The optimized graph.
	 * @param links The links of the graph.
	 * @param mapIds The nodes to check (session of each one). The other nodes of
	 *        the graph (e.g., intermediate nodes) are not checked.
	 * @param processState Progress messages and cancellation, can be null.
	 * @param loopClosures The loop closures detected (kUserClosure).
	 * @param optimizedPoses The graph optimized with them.
	 * @return The number of loop closures detected, or -1 if canceled (unless
	 *         keepLoopClosuresOnCancel is true), if the optimization failed, or if
	 *         graph optimization is disabled (Optimizer/Iterations=0).
	 */
	int detect(
			const std::map<int, Transform> & poses,
			const std::multimap<int, Link> & links,
			const std::map<int, int> & mapIds,
			const ProgressState * processState,
			std::list<Link> & loopClosures,
			std::map<int, Transform> & optimizedPoses);

private:
	ParametersMap parameters_;
	Options options_;
	NodeLoader nodeLoader_;
	Registration registration_;
	InformationFromCovariance informationFromCovariance_;
	CandidateFilter candidateFilter_;
	std::string candidateFilterDescription_;
	bool proximityBySpace_;
	bool optimizeFromGraphEnd_;
	float optimizationMaxError_;
};

} // namespace rtabmap

#endif /* CORELIB_SRC_LOOPCLOSURELOCALSEARCH_H_ */
