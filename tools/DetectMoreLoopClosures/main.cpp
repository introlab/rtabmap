/*
Copyright (c) 2010-2016, Mathieu Labbe - IntRoLab - Universite de Sherbrooke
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

#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/Memory.h>
#include <rtabmap/core/global_map/OccupancyGrid.h>
#include <rtabmap/core/util3d.h>
#include <rtabmap/core/util3d_filtering.h>
#include <rtabmap/core/util3d_transforms.h>
#include <rtabmap/core/util3d_surface.h>
#include <rtabmap/utilite/UMath.h>
#include <rtabmap/utilite/UTimer.h>
#include <rtabmap/utilite/UFile.h>
#include <rtabmap/utilite/UStl.h>
#include <pcl/filters/filter.h>
#include <pcl/io/ply_io.h>
#include <pcl/io/obj_io.h>
#include <pcl/common/common.h>
#include <pcl/surface/poisson.h>
#include <stdio.h>
#include <signal.h>
#include <iostream>
#include <list>

using namespace rtabmap;

void showUsage(int exitCode = 1)
{
	printf("\nUsage:\n"
			"rtabmap-detectMoreLoopClosures [options] database.db\n"
			"Options:\n"
			"    -h, --help    Show this help.\n"
			"    -r #          Cluster radius (default 1 m).\n"
			"    -rx #         Cluster radius min (default 0 m).\n"
			"    -a #          Cluster angle (default 30 deg, 0 = any orientation).\n"
			"    -i #          Iterations (default 1), each one on the graph optimized by the previous ones.\n"
			"    --intra       Add only intra-session loop closures.\n"
			"    --inter       Add only inter-session loop closures.\n"
			"    --session #   Add loop closures only from/to that map session ID (use -1 for last session).\n"
			"    --from-id #   Add loop closures only from/to nodes with ID >= this one (default 0: no lower bound).\n"
			"    --to-id #     Add loop closures only from/to nodes with ID <= this one (default 0: no upper bound).\n"
			"                  With both, at least one node of each loop closure is in [from-id,to-id].\n"
			"                  Ctrl-C saves the loop closures found so far: use --from-id to resume.\n"
			"    --threads #   Number of loop closure candidates registered and validated in\n"
			"                  parallel (default 1, 0 = number of cores). Candidates of a batch\n"
			"                  are validated against the same graph, then together (checked\n"
			"                  again one by one if not valid together): same result as 1 thread.\n"
			"    -n, --dry-run Detect loop closures without saving them in the database, then\n"
			"                  (at the end or on Ctrl-C) ask whether to save them (default no).\n"
			"    --cache-size # Size (MB) of the cache of loaded nodes, so that a node in many\n"
			"                  candidates is not loaded again from the database (default 1024,\n"
			"                  0 to disable).\n"
			"\n%s", Parameters::showUsage());
	exit(exitCode);
}

bool g_loopForever = true;
class PrintProgressState : public ProgressState
{
public:
	PrintProgressState() :
		stamp_(UTimer::now())
	{}
	virtual bool callback(const std::string & msg) const
	{
		if(!msg.empty())
			printf("[%f] %s \n", UTimer::now()-stamp_, msg.c_str());
		return g_loopForever;
	}
private:
	double stamp_;
};
PrintProgressState progress;

// catch ctrl-c
void sighandler(int sig)
{
	printf("\nSignal %d caught...\n", sig);
	g_loopForever = false;
	progress.setCanceled(true);
}

int main(int argc, char * argv[])
{
	signal(SIGABRT, &sighandler);
	signal(SIGTERM, &sighandler);
	signal(SIGINT, &sighandler);

	ULogger::setType(ULogger::kTypeConsole);
	ULogger::setLevel(ULogger::kWarning);

	for(int i=1; i<argc; ++i)
	{
		if(std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0)
		{
			showUsage(0);
		}
	}
	if(argc < 2)
	{
		showUsage();
	}

	float clusterRadiusMin = 0.0f;
	float clusterRadiusMax = 1.0f;
	float clusterAngle = CV_PI/6.0f;
	int iterations = 1;
	bool intraSession = false;
	bool interSession = false;
	int fromToMapId = -2;
	int fromNodeId = 0;
	int toNodeId = 0;
	int threads = 1;
	bool dryRun = false;
	int cacheSizeMB = 1024;
	for(int i=1; i<argc-1; ++i)
	{
		if(std::strcmp(argv[i], "--intra") == 0)
		{
			intraSession = true;
			if(interSession)
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "--inter") == 0)
		{
			interSession = true;
			if(intraSession)
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "-r") == 0)
		{
			++i;
			if(i<argc-1)
			{
				clusterRadiusMax = uStr2Float(argv[i]);
			}
			else
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "-rx") == 0)
		{
			++i;
			if(i<argc-1)
			{
				clusterRadiusMin = uStr2Float(argv[i]);
			}
			else
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "-a") == 0)
		{
			++i;
			if(i<argc-1)
			{
				clusterAngle = uStr2Float(argv[i])*CV_PI/180.0f;
			}
			else
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "-i") == 0)
		{
			++i;
			if(i<argc-1)
			{
				iterations = uStr2Int(argv[i]);
			}
			else
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "--session") == 0)
		{
			++i;
			if(i<argc-1)
			{
				fromToMapId = uStr2Int(argv[i]);
			}
			else
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "--from-id") == 0)
		{
			++i;
			if(i<argc-1)
			{
				fromNodeId = uStr2Int(argv[i]);
			}
			else
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "--threads") == 0)
		{
			++i;
			if(i<argc-1)
			{
				threads = uStr2Int(argv[i]);
			}
			else
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "--dry-run") == 0 || std::strcmp(argv[i], "-n") == 0)
		{
			dryRun = true;
		}
		else if(std::strcmp(argv[i], "--cache-size") == 0)
		{
			++i;
			if(i<argc-1)
			{
				cacheSizeMB = uStr2Int(argv[i]);
			}
			else
			{
				showUsage();
			}
		}
		else if(std::strcmp(argv[i], "--to-id") == 0)
		{
			++i;
			if(i<argc-1)
			{
				toNodeId = uStr2Int(argv[i]);
			}
			else
			{
				showUsage();
			}
		}
	}
	if(fromNodeId < 0 || toNodeId < 0 || (fromNodeId > 0 && toNodeId > 0 && fromNodeId > toNodeId))
	{
		printf("Invalid node ID range: --from-id %d --to-id %d\n", fromNodeId, toNodeId);
		showUsage();
	}
	ParametersMap inputParams = Parameters::parseArguments(argc,  argv);

	// Add some optimizations (soft set, can be overriden by arguments)
	inputParams.insert(ParametersPair(Parameters::kMemLoadVisualLocalFeaturesOnInit(), "false")); // don't need features already loaded in RAM
	inputParams.insert(ParametersPair(Parameters::kMemIncrementalMemory(), "true")); // should be incremental to update links
	inputParams.insert(ParametersPair(Parameters::kRGBDLoopClosureReextractFeatures(), "false")); // use features of the nodes, needed to register in parallel
	inputParams.insert(ParametersPair(Parameters::kMemInitWMWithAllNodes(), "true")); // so that the saved optimized graph (all nodes) is used as initial guess

	std::string dbPath = argv[argc-1];
	if(!UFile::exists(dbPath))
	{
		printf("Database %s doesn't exist!\n", dbPath.c_str());
	}

	printf("\nDatabase: %s\n", dbPath.c_str());
	printf("Cluster radius min = %f m\n", clusterRadiusMin);
	printf("Cluster radius max = %f m\n", clusterRadiusMax);
	printf("Cluster angle = %f deg%s\n", clusterAngle*180.0f/CV_PI, clusterAngle<=0.0f?" (any orientation)":"");
	if(intraSession)
	{
		printf("Intra-session only\n");
	}
	else if(interSession)
	{
		printf("Inter-session only\n");
	}
	if(fromNodeId > 0 || toNodeId > 0)
	{
		printf("Node ID range = [%d,%d] (0=unbounded)\n", fromNodeId, toNodeId);
	}
	printf("Threads = %d%s\n", threads, threads<=0?" (number of cores)":"");
	printf("Node cache size = %d MB\n", cacheSizeMB);
	if(dryRun)
	{
		printf("Dry run: loop closures won't be saved in the database, unless confirmed at the end\n");
	}

	if(!intraSession && !interSession)
	{
		intraSession = true;
		interSession = true;
	}

	// Get parameters
	ParametersMap parameters;
	DBDriver * driver = DBDriver::create();
	if(driver->openConnection(dbPath))
	{
		parameters = driver->getLastParameters();
		driver->closeConnection(false);
	}
	else
	{
		UERROR("Cannot open database %s!", dbPath.c_str());
	}
	delete driver;

	for(ParametersMap::iterator iter=inputParams.begin(); iter!=inputParams.end(); ++iter)
	{
		printf(" Using parameter \"%s=%s\" from arguments\n", iter->first.c_str(), iter->second.c_str());
	}

	// Get the global optimized map
	Rtabmap rtabmap;
	printf("Initialization...\n");
	UTimer timer;
	ParametersMap originalParameters = parameters;
	uInsert(parameters, inputParams);

	// This avoids to load original descriptors in the dictionary
	// to save RAM and intialization time (we don't need the dictionary for this tool)
	rtabmap.setDummyDictionary(true); // should be set before Rtabmap::init()
	
	rtabmap.init(parameters, dbPath);
	printf("Initialization... done! (%f sec)\n", timer.ticks());

	// detectMoreLoopClosures would clear the optimized map if loop closures are detected
	float xMin, yMin, cellSize;
	bool haveOptimizedMap = !rtabmap.getMemory()->load2DMap(xMin, yMin, cellSize).empty();

	if(fromToMapId <= -2)
	{
		fromToMapId = -1; // means all below
	}
	else
	{
		bool last = false;
		if(fromToMapId == -1)
		{
			// get last session ID
			last = true;
			fromToMapId = rtabmap.getMemory()->getMapId(rtabmap.getMemory()->getLastSignatureId(), true);
		}
		printf("From/To Session ID = %d%s\n", fromToMapId, last?" (last session)":"");
	}

	printf("Detecting...\n");
	// On interruption (ctrl-c), keep the loop closures found so far.
	// With --dry-run, detect without adding them, they are added only if confirmed.
	std::list<Link> loopClosures;
	int detected = rtabmap.detectMoreLoopClosures(clusterRadiusMax, clusterAngle, iterations, intraSession, interSession, &progress, clusterRadiusMin, fromToMapId, fromNodeId, toNodeId, true, threads, dryRun, cacheSizeMB, &loopClosures);
	bool interrupted = !g_loopForever;
	bool saved = !dryRun && detected > 0;
	if(detected < 0)
	{
		printf("Loop closure detection failed!\n");
	}
	else if(dryRun)
	{
		printf("Dry run: %s %d loop closure(s).\n", interrupted?"detection interrupted after finding":"found", detected);
		if(detected > 0)
		{
			printf("Save them in the database? [y/N] ");
			fflush(stdout);
			std::string answer;
			std::getline(std::cin, answer);
			if(answer == "y" || answer == "Y" || answer == "yes")
			{
				printf("Adding the %d loop closure(s)...\n", detected);
				saved = rtabmap.addLoopClosures(loopClosures) > 0;
			}
			else
			{
				printf("Not saved.\n");
			}
		}
	}
	else if(interrupted)
	{
		printf("Detection interrupted. Saving the %d loop closure(s) found so far...\n", detected);
	}
	if(saved && haveOptimizedMap)
	{
		printf("The database has a global occupancy grid, regenerating one with new optimized graph!\n");
		LocalGridCache cache;
		OccupancyGrid grid(&cache, parameters);
		std::map<int, Transform> optimizedPoses = rtabmap.getLocalOptimizedPoses();
		for(std::map<int, Transform>::iterator iter=optimizedPoses.lower_bound(0); iter!=optimizedPoses.end(); ++iter)
		{
			SensorData data = rtabmap.getMemory()->getNodeData(iter->first, false, false, false, true);
			data.uncompressData();
			if(data.gridCellSize() > 0.0f) // skip nodes without local grid
			{
				cache.add(iter->first, data.gridGroundCellsRaw(), data.gridObstacleCellsRaw(), data.gridEmptyCellsRaw(), data.gridCellSize(), data.gridViewPoint());
			}
		}
		grid.update(optimizedPoses);
		cv::Mat map = grid.getMap(xMin, yMin);
		if(map.empty())
		{
			printf("Could not generate the global occupancy grid!\n");
		}
		else
		{
			rtabmap.getMemory()->save2DMap(map, xMin, yMin, cellSize);
			printf("Save new global occupancy grid!\n");
		}
	}

	// Restore original parameters before saving back the database
	rtabmap.parseParameters(originalParameters);

	rtabmap.close(saved);

	// A negative count is a failure, and an interrupted detection is not complete
	// (even if the loop closures found so far are saved).
	// Finding zero new loop closures is a valid outcome, so exit 0.
	return detected<0 || interrupted?1:0;
}
