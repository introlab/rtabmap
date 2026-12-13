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

#ifndef CORELIB_SRC_ICP_LIBPOINTMATCHER_POOL_H_
#define CORELIB_SRC_ICP_LIBPOINTMATCHER_POOL_H_

#include "libpointmatcher.h"
#include <rtabmap/utilite/ULogger.h>
#include <rtabmap/utilite/UMutex.h>
#include <functional>
#include <utility>
#include <vector>

namespace rtabmap {

// libpointmatcher's ICP keeps state between calls (matcher, transformation
// checkers, error minimizer), so an instance cannot be used by multiple
// threads at the same time. The pool gives an available instance per call,
// creating a new one only when all of them are in use.
class LibpointmatcherICPPool
{
public:
	explicit LibpointmatcherICPPool(const std::function<void(void *&, void *&)> & create) :
		create_(create)
	{}
	~LibpointmatcherICPPool()
	{
		for(size_t i=0; i<all_.size(); ++i)
		{
			delete all_[i].first;
			delete all_[i].second;
		}
	}
	void add(void * icp, void * icpFilters)
	{
		UScopeMutex lock(mutex_);
		all_.push_back(std::make_pair((PM::ICP*)icp, (PM::ICP*)icpFilters));
		available_.push_back(all_.back());
	}
	std::pair<PM::ICP*, PM::ICP*> acquire()
	{
		UScopeMutex lock(mutex_);
		if(available_.empty())
		{
			void * icp = 0;
			void * icpFilters = 0;
			create_(icp, icpFilters);
			all_.push_back(std::make_pair((PM::ICP*)icp, (PM::ICP*)icpFilters));
			UDEBUG("Created libpointmatcher ICP instance %d", (int)all_.size());
			return all_.back();
		}
		std::pair<PM::ICP*, PM::ICP*> instance = available_.back();
		available_.pop_back();
		return instance;
	}
	void release(const std::pair<PM::ICP*, PM::ICP*> & instance)
	{
		UScopeMutex lock(mutex_);
		available_.push_back(instance);
	}
private:
	std::function<void(void *&, void *&)> create_;
	UMutex mutex_;
	std::vector<std::pair<PM::ICP*, PM::ICP*> > all_;
	std::vector<std::pair<PM::ICP*, PM::ICP*> > available_;
};

// Takes an instance from the pool for the scope of a call.
class LibpointmatcherICPLease
{
public:
	explicit LibpointmatcherICPLease(LibpointmatcherICPPool * pool) :
		pool_(pool),
		instance_((PM::ICP*)0, (PM::ICP*)0)
	{
		if(pool_)
		{
			instance_ = pool_->acquire();
		}
	}
	~LibpointmatcherICPLease()
	{
		if(pool_)
		{
			pool_->release(instance_);
		}
	}
	PM::ICP * icp() const {return instance_.first;}
	PM::ICP * icpFilters() const {return instance_.second;}
private:
	LibpointmatcherICPLease(const LibpointmatcherICPLease &);
	LibpointmatcherICPLease & operator=(const LibpointmatcherICPLease &);
	LibpointmatcherICPPool * pool_;
	std::pair<PM::ICP*, PM::ICP*> instance_;
};

} // namespace rtabmap

#endif /* CORELIB_SRC_ICP_LIBPOINTMATCHER_POOL_H_ */
