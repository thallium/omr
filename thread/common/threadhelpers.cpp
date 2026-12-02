/*******************************************************************************
 * Copyright IBM Corp. and others 1991
 *
 * This program and the accompanying materials are made available under
 * the terms of the Eclipse Public License 2.0 which accompanies this
 * distribution and is available at https://www.eclipse.org/legal/epl-2.0/
 * or the Apache License, Version 2.0 which accompanies this distribution and
 * is available at https://www.apache.org/licenses/LICENSE-2.0.
 *
 * This Source Code may also be made available under the following
 * Secondary Licenses when the conditions for such availability set
 * forth in the Eclipse Public License, v. 2.0 are satisfied: GNU
 * General Public License, version 2 with the GNU Classpath
 * Exception [1] and GNU General Public License, version 2 with the
 * OpenJDK Assembly Exception [2].
 *
 * [1] https://www.gnu.org/software/classpath/license.html
 * [2] https://openjdk.org/legal/assembly-exception.html
 *
 * SPDX-License-Identifier: EPL-2.0 OR Apache-2.0 OR GPL-2.0-only WITH Classpath-exception-2.0 OR GPL-2.0-only WITH OpenJDK-assembly-exception-1.0
 *******************************************************************************/

#include "AtomicSupport.hpp"

#if !defined(OMR_OS_WINDOWS)
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#if defined(LINUX)
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sched.h>
#endif /* defined(LINUX) */
#endif /* !defined(OMR_OS_WINDOWS) */

extern "C" {

#include "thrtypes.h"
#include "threaddef.h"
#include "ut_j9thr.h"

void
omrthread_monitor_pin(omrthread_monitor_t monitor, omrthread_t self)
{
	VM_AtomicSupport::add(&monitor->pinCount, 1);
}

void
omrthread_monitor_unpin(omrthread_monitor_t monitor, omrthread_t self)
{
	VM_AtomicSupport::subtract(&monitor->pinCount, 1);
}

#if defined(OMR_THR_THREE_TIER_LOCKING)

/**
 * Spin on a monitor's spinlockState field until we can atomically swap out a value of SPINLOCK_UNOWNED
 * for the value SPINLOCK_OWNED.
 *
 * @param[in] self the current omrthread_t
 * @param[in] monitor the monitor whose spinlock will be acquired
 *
 * @return 0 on success, -1 on failure
 */
intptr_t
omrthread_spinlock_acquire(omrthread_t self, omrthread_monitor_t monitor)
{
	volatile uintptr_t *target = (volatile uintptr_t *)&monitor->spinlockState;
	intptr_t result = -1;
	uintptr_t oldState = J9THREAD_MONITOR_SPINLOCK_UNOWNED;
	uintptr_t newState = J9THREAD_MONITOR_SPINLOCK_OWNED;
	omrthread_library_t const lib = self->library;

#if defined(OMR_THR_JLM)
	J9ThreadMonitorTracing *tracing = NULL;
	if (OMR_ARE_ALL_BITS_SET(lib->flags, J9THREAD_LIB_FLAG_JLM_ENABLED)) {
		tracing = monitor->tracing;
	}
#endif /* OMR_THR_JLM */

	uintptr_t spinCount3Init = monitor->spinCount3;
	uintptr_t spinCount2Init = monitor->spinCount2;
	uintptr_t spinCount1Init = monitor->spinCount1;

#if defined(OMR_THR_SPIN_WAKE_CONTROL)
	BOOLEAN spinning = TRUE;
	if (OMRTHREAD_IGNORE_SPIN_THREAD_BOUND != lib->maxSpinThreads) {
		uintptr_t oldSpinThreads = 0;
		do {
			oldSpinThreads = monitor->spinThreads;
			if (oldSpinThreads >= lib->maxSpinThreads) {
				spinCount1Init = 1;
				spinCount2Init = 1;
				spinCount3Init = 1;
				spinning = FALSE;
				break;
			}
		} while (oldSpinThreads != VM_AtomicSupport::lockCompareExchange(
				&monitor->spinThreads, oldSpinThreads, oldSpinThreads + 1));
	}
#endif /* defined(OMR_THR_SPIN_WAKE_CONTROL) */

	uintptr_t spinCount3 = spinCount3Init;
	uintptr_t spinCount2 = spinCount2Init;

	for (; spinCount3 > 0; spinCount3--) {
		for (spinCount2 = spinCount2Init; spinCount2 > 0; spinCount2--) {
			/* Try to put 0 into the target field (-1 indicates free)'. */
			if (oldState == VM_AtomicSupport::lockCompareExchange(target, oldState, newState, true)) {
				result = 0;
				VM_AtomicSupport::readBarrier();
				goto update_jlm;
			}
			/* Stop spinning if adaptive spin heuristic disables spinning */
			if (OMR_ARE_ALL_BITS_SET(monitor->flags, J9THREAD_MONITOR_DISABLE_SPINNING)) {
				goto update_jlm;
			}
			VM_AtomicSupport::yieldCPU();
			/* begin tight loop */
			for (uintptr_t spinCount1 = spinCount1Init; spinCount1 > 0; spinCount1--)	{
				VM_AtomicSupport::nop();
			} /* end tight loop */
		}
#if defined(OMR_THR_YIELD_ALG)
		omrthread_yield_new(spinCount3);
#else /* OMR_THR_YIELD_ALG */
		omrthread_yield();
#endif /* OMR_THR_YIELD_ALG */
	}

update_jlm:
#if defined(OMR_THR_JLM)
	if (NULL != tracing) {
		/* Add JLM counts atomically:
		 * let m=spinCount3Init, n=spinCount2Init
		 * let i=spinCount2, j=spinCount3
		 *
		 * after partial set of spins (0 == result),
		 * yield_count += m-j, spin2_count += ((m-j)*n)+(n-i+1)
		 *
		 * after complete set of spins (-1 == result),
		 * yield_count += m, spin2_count += m*n
		 */
		uintptr_t yield_count = spinCount3Init - spinCount3;
		uintptr_t spin2_count = yield_count * spinCount2Init;
		if (0 != yield_count) {
			spin2_count += (spinCount2Init - spinCount2 + 1);
		}
		VM_AtomicSupport::add(&tracing->yield_count, yield_count);
		VM_AtomicSupport::add(&tracing->spin2_count, spin2_count);
	}
#endif /* OMR_THR_JLM */

#if defined(OMR_THR_SPIN_WAKE_CONTROL)
	if (spinning && (OMRTHREAD_IGNORE_SPIN_THREAD_BOUND != lib->maxSpinThreads)) {
		VM_AtomicSupport::subtract(&monitor->spinThreads, 1);
	}
#endif /* defined(OMR_THR_SPIN_WAKE_CONTROL) */

	return result;
}

/**
  * Try to atomically swap out a value of SPINLOCK_UNOWNED from
  * a monitor's spinlockState field for the value SPINLOCK_OWNED.
  *
  * @param[in] self the current omrthread_t
  * @param[in] monitor the monitor whose spinlock will be acquired
  *
  * @return 0 on success, -1 on failure
  */
intptr_t
omrthread_spinlock_acquire_no_spin(omrthread_t self, omrthread_monitor_t monitor)
{
	intptr_t result = -1;
	volatile uintptr_t *target = (volatile uintptr_t *)&monitor->spinlockState;
	uintptr_t oldState = J9THREAD_MONITOR_SPINLOCK_UNOWNED;
	uintptr_t newState = J9THREAD_MONITOR_SPINLOCK_OWNED;
	if (oldState == VM_AtomicSupport::lockCompareExchange(target, oldState, newState, true)) {
		result = 0;
		VM_AtomicSupport::readBarrier();
	}
	return result;
}

/**
  * Atomically swap in a new value for a monitor's spinlockState.
  *
  * @param[in] monitor the monitor to modify
  * @param[in] newState the new value for spinlockState
  *
  * @return the previous value for spinlockState
  */
uintptr_t
omrthread_spinlock_swapState(omrthread_monitor_t monitor, uintptr_t newState)
{
	volatile uintptr_t *target = (volatile uintptr_t *)&monitor->spinlockState;
	/* If we are writing in UNOWNED, we are exiting the critical section, therefore
	 * have to finish up any writes.
	 */
	if (J9THREAD_MONITOR_SPINLOCK_UNOWNED == newState) {
		VM_AtomicSupport::writeBarrier();
	}
	uintptr_t oldState = VM_AtomicSupport::set(target, newState);
	/* If we entered the critical section, (i.e. we swapped out UNOWNED) then
	 * we have to issue a readBarrier.
	 */
	if (J9THREAD_MONITOR_SPINLOCK_UNOWNED == oldState) {
		VM_AtomicSupport::readBarrier();
	}
	return oldState;
}

#if defined(OMR_THR_MCS_LOCKS)
/**
 * Acquire the MCS lock.
 *
 * @param[in] self the current omrthread_t
 * @param[in] monitor the monitor to be acquired
 * @param[in] mcsNode the MCS node belonging to self
 * @param[in] retry specifies if a MCS node is reused in which case the MCS lock queue
 * and MCS node characteristics should not be updated. Only spinning should be performed
 * against mcsNode->blocked.
 *
 * @return 0 on success, -1 on failure
 */
intptr_t
omrthread_mcs_lock(omrthread_t self, omrthread_monitor_t monitor, omrthread_mcs_node_t mcsNode, BOOLEAN retry)
{
#if defined(THREAD_ASSERTS)
	ASSERT(mcsNode != NULL);
#endif /* defined(THREAD_ASSERTS) */

	intptr_t result = -1;
	omrthread_mcs_node_t predecessor = NULL;

#if defined(OMR_THR_SPIN_WAKE_CONTROL)
	BOOLEAN spinning = FALSE;
	omrthread_library_t const lib = self->library;
#endif /* defined(OMR_THR_SPIN_WAKE_CONTROL) */

	if (!retry) {
		/* Initialize the MCS node. */
		mcsNode->queueNext = NULL;
		mcsNode->monitor = NULL;
		mcsNode->thread = self;
		mcsNode->blocked = OMRTHREAD_MCS_THREAD_BLOCKED;

		/* Install the mcsNode at the tail of the MCS lock queue (monitor->queueTail). */
		predecessor = (omrthread_mcs_node_t)VM_AtomicSupport::set(
				(volatile uintptr_t *)&monitor->queueTail,
				(uintptr_t)mcsNode);
	}

	if ((NULL != predecessor) || retry) {
		/* If a predecessor MCS node exists, then the current thread blocks (waits) until it receives
		 * a notification from the thread that owns the predecessor MCS node.
		 */
		if (!retry) {
			/* Enqueue the mcsNode next to the predecessor node in the MCS lock queue. */
			predecessor->queueNext = mcsNode;
			VM_AtomicSupport::writeBarrier();
		}

		uintptr_t spinCount3Init = monitor->spinCount3;
		uintptr_t spinCount2Init = monitor->spinCount2;
		uintptr_t spinCount1Init = monitor->spinCount1;

#if defined(OMR_THR_SPIN_WAKE_CONTROL)
		spinning = TRUE;
		if (OMRTHREAD_IGNORE_SPIN_THREAD_BOUND != lib->maxSpinThreads) {
			uintptr_t oldSpinThreads = 0;
			do {
				oldSpinThreads = monitor->spinThreads;
				if (oldSpinThreads >= lib->maxSpinThreads) {
					spinCount1Init = 1;
					spinCount2Init = 1;
					spinCount3Init = 1;
					spinning = FALSE;
					break;
				}
			} while (oldSpinThreads != VM_AtomicSupport::lockCompareExchange(
					&monitor->spinThreads, oldSpinThreads, oldSpinThreads + 1));
		}
#endif /* defined(OMR_THR_SPIN_WAKE_CONTROL) */

		/* Three-tier busy-wait loop checks if the mcsNode->blocked value is reset by the thread
		 * that owns the predecessor node. A similar three-tier busy-wait loop is also used in
		 * omrthread_spinlock_acquire, where the loop has a compare-and-swap operation.
		 * TODO: Optimize the MCS lock's three-tier busy-wait loop to account for the absent
		 * compare-and-swap operation; this corresponds to an increase in spin parameters.
		 */
		for (uintptr_t spinCount3 = spinCount3Init; spinCount3 > 0; spinCount3--) {
			for (uintptr_t spinCount2 = spinCount2Init; spinCount2 > 0; spinCount2--) {
				/* Check if the thread can acquire the lock. */
				if (OMRTHREAD_MCS_THREAD_ACQUIRE == mcsNode->blocked) {
					goto lockAcquired;
				}
				/* Stop spinning if adaptive spin heuristic disables spinning. */
				if (OMR_ARE_ALL_BITS_SET(monitor->flags, J9THREAD_MONITOR_DISABLE_SPINNING)) {
					goto exit;
				}
				VM_AtomicSupport::yieldCPU();
				/* Begin tight loop. */
				for (uintptr_t spinCount1 = spinCount1Init; spinCount1 > 0; spinCount1--) {
					VM_AtomicSupport::nop();
				} /* End tight loop. */
			}
#if defined(OMR_THR_YIELD_ALG)
			omrthread_yield_new(spinCount3);
#else /* OMR_THR_YIELD_ALG */
			omrthread_yield();
#endif /* OMR_THR_YIELD_ALG */
		}
	} else {
		/* The lock can be acquired since no predecessor MCS node exists. */
		mcsNode->blocked = OMRTHREAD_MCS_THREAD_ACQUIRE;
lockAcquired:
		/* monitor->spinlockState is maintained for compatibility with the existing omrthread API. */
		monitor->spinlockState = J9THREAD_MONITOR_SPINLOCK_OWNED;
		result = 0;

		mcsNode->monitor = monitor;

		if (NULL == self->mcsNodes->stackHead) {
			self->mcsNodes->stackHead = mcsNode;
			mcsNode->stackNext = NULL;
		} else {
			omrthread_mcs_node_t oldMCSNode = self->mcsNodes->stackHead;
			self->mcsNodes->stackHead = mcsNode;
			mcsNode->stackNext = oldMCSNode;
		}
	}

exit:
#if defined(OMR_THR_SPIN_WAKE_CONTROL)
	if (spinning && (OMRTHREAD_IGNORE_SPIN_THREAD_BOUND != lib->maxSpinThreads)) {
		VM_AtomicSupport::subtract(&monitor->spinThreads, 1);
	}
#endif /* defined(OMR_THR_SPIN_WAKE_CONTROL) */
	return result;
}

/**
 * Try to acquire the MCS lock.
 *
 * @param[in] self the current omrthread_t
 * @param[in] monitor the monitor to be acquired
 * @param[in] mcsNode the MCS node belonging to self
 *
 * @return 0 on success, -1 on failure
 */
intptr_t
omrthread_mcs_trylock(omrthread_t self, omrthread_monitor_t monitor, omrthread_mcs_node_t mcsNode)
{
#if defined(THREAD_ASSERTS)
	ASSERT(mcsNode != NULL);
#endif /* defined(THREAD_ASSERTS) */

	intptr_t result = -1;
	uintptr_t oldState = 0;

	/* Initialize the MCS node. */
	mcsNode->queueNext = NULL;
	mcsNode->blocked = OMRTHREAD_MCS_THREAD_BLOCKED;
	mcsNode->monitor = NULL;
	mcsNode->thread = self;

	/* If monitor->queueTail is NULL (no-one is waiting to acquire the lock), then it is
	 * swapped with the mcsNode, and the lock is acquired. */
	if (oldState == VM_AtomicSupport::lockCompareExchange(
			(volatile uintptr_t *)&monitor->queueTail,
			(uintptr_t)oldState,
			(uintptr_t)mcsNode)
	) {
		/* monitor->spinlockState is maintained for compatibility with the existing omrthread API. */
		monitor->spinlockState = J9THREAD_MONITOR_SPINLOCK_OWNED;

		mcsNode->monitor = monitor;
		mcsNode->blocked = OMRTHREAD_MCS_THREAD_ACQUIRE;

		if (NULL == self->mcsNodes->stackHead) {
			self->mcsNodes->stackHead = mcsNode;
			mcsNode->stackNext = NULL;
		} else {
			omrthread_mcs_node_t oldMCSNode = self->mcsNodes->stackHead;
			self->mcsNodes->stackHead = mcsNode;
			mcsNode->stackNext = oldMCSNode;
		}
		result = 0;
	}

	return result;
}

/**
 * Unlock the MCS lock.
 *
 * @param[in] self the current omrthread_t
 * @param[in] monitor the monitor to be released
 *
 * @return the next thread which will acquire the lock
 */
omrthread_t
omrthread_mcs_unlock(omrthread_t self, omrthread_monitor_t monitor)
{
	omrthread_t nextThread = NULL;

	omrthread_mcs_node_t mcsNode = self->mcsNodes->stackHead;
	omrthread_mcs_node_t prevMcsNode = mcsNode;
	while (mcsNode->monitor != monitor) {
		mcsNode = mcsNode->stackNext;
		if (mcsNode->monitor != monitor) {
			prevMcsNode = mcsNode;
		}
	}

#if defined(THREAD_ASSERTS)
	ASSERT(mcsNode != NULL);
	ASSERT(mcsNode->monitor == monitor);
	ASSERT(mcsNode->thread == self);
#endif /* defined(THREAD_ASSERTS) */

	/* Get the successor of the mcsNode. */
	if (NULL == mcsNode->queueNext) {
		/* If no successor exists, then the mcsNode is at the tail of the MCS lock queue.
		 * Release the lock by replacing the mcsNode at the tail of the queue with NULL.
		 */
		uintptr_t newState = 0;
		if ((uintptr_t)mcsNode == VM_AtomicSupport::lockCompareExchange((volatile uintptr_t *)&monitor->queueTail, (uintptr_t)mcsNode, newState)) {
			monitor->spinlockState = J9THREAD_MONITOR_SPINLOCK_UNOWNED;
			goto lockReleased;
		}

		/* Another thread is recording a successor in mcsNode->queueNext. Wait for the thread
		 * to record the successor.
		 */
		while (NULL == mcsNode->queueNext) {
			VM_AtomicSupport::yieldCPU();
		}
	}

	/* monitor->spinlockState is maintained for compatibility with the existing omrthread API. */
	monitor->spinlockState = J9THREAD_MONITOR_SPINLOCK_UNOWNED;

	/* Allow the successor to acquire the lock. */
	mcsNode->queueNext->blocked = OMRTHREAD_MCS_THREAD_ACQUIRE;

	nextThread = mcsNode->queueNext->thread;
lockReleased:
	/* Pop the mcsNode from the thread's MCS node stack. */
	if (mcsNode == self->mcsNodes->stackHead) {
		self->mcsNodes->stackHead = mcsNode->stackNext;
	} else {
		prevMcsNode->stackNext = mcsNode->stackNext;
	}

	/* Return the MCS node to the thread's MCS node pool since it is no longer used. */
	omrthread_mcs_node_free(self, mcsNode);

	return nextThread;
}

/**
 * Allocate memory and get an instance of OMRThreadMCSNode.
 *
 * @param[in] self the current omrthread_t
 *
 * @return a pointer to a new OMRThreadMCSNode on success and NULL on failure
 */
omrthread_mcs_node_t
omrthread_mcs_node_allocate(omrthread_t self)
{
	/* An instance of J9Pool is used per thread to manage memory for a thread's
	 * MCS nodes.
	 */
	return (omrthread_mcs_node_t)pool_newElement(self->mcsNodes->pool);
}

/**
 * Free memory and return the instance of OMRThreadMCSNode.
 *
 * @param[in] self the current omrthread_t
 * @param[in] mcsNode the MCS node belonging to self
 *
 * @return void
 */
void
omrthread_mcs_node_free(omrthread_t self, omrthread_mcs_node_t mcsNode)
{
	if (NULL != mcsNode) {
		/* Clear the fields of the mcsNode. */
		mcsNode->stackNext = NULL;
		mcsNode->queueNext = NULL;
		mcsNode->thread = NULL;
		mcsNode->blocked = OMRTHREAD_MCS_THREAD_BLOCKED;

		pool_removeElement(self->mcsNodes->pool, mcsNode);
	}
}
#endif /* defined(OMR_THR_MCS_LOCKS) */

#endif /* OMR_THR_THREE_TIER_LOCKING */

/**
 * Check the current state of the thread flag. The return value is used
 * by omrthread_park and omrthread_park_spin.
 * @param[in] thread the current omrthread_t
 *
 * @return 0 if no checked bit is set
 * J9THREAD_INTERRUPTED if the thread was interrupted while parked<br>
 * J9THREAD_PRIORITY_INTERRUPTED if the thread was priority interrupted or aborted while parked<br>
 * J9THREAD_UNPARKED if the thread has been unparked. Note: this return value is only for internal
 * use and should not be returned by omrthread_park
 */
intptr_t
omrthread_park_check_flags(omrthread_t thread)
{
	intptr_t rc = 0;
	if (OMR_ARE_ANY_BITS_SET(thread->flags, J9THREAD_FLAG_UNPARKED)) {
		rc = J9THREAD_UNPARKED;
	} else if (OMR_ARE_ANY_BITS_SET(thread->flags, J9THREAD_FLAG_INTERRUPTED)) {
		rc = J9THREAD_INTERRUPTED;
	} else if (OMR_ARE_ANY_BITS_SET(thread->flags, (J9THREAD_FLAG_PRIORITY_INTERRUPTED | J9THREAD_FLAG_ABORTED))) {
		rc = J9THREAD_PRIORITY_INTERRUPTED;
	}
	return rc;
}

#if defined(OMR_THR_YIELD_ALG)
static void parkAdaptOversleep(omrthread_library_t lib, uintptr_t requestedUs, uint64_t elapsedNs);

/**
 * Helper function to be called by omrthread_park to spin or sleep the current thread before waiting
 * on the condition variable.
 *
 * @param[in] self the current omrthread_t
 * @param[in] millis millis argument of the calling omrthread_park
 * @param[in] nanos nanos argument of the calling omrthread_park
 * @param[out] sleptDuration the elapsed time of sleep when sleep count is exhausted or the thread
 * is unparked
 * @param[in] sleepTimeOverride sleep time in usecs to use instead of lib->parkSleepTime if non-zero
 *
 * @return 0 if the thread hasn't been unparked or timed out after spinning or sleeping
 * J9THREAD_INTERRUPTED if the thread was interrupted while parked<br>
 * J9THREAD_PRIORITY_INTERRUPTED if the thread was priority interrupted or aborted while parked<br>
 * J9THREAD_TIMED_OUT if the timeout expired<br>
 * J9THREAD_UNPARKED if the thread has been unparked. Note: this return value is only for internal
 * use and should not be returned by omrthread_park
 */
intptr_t
omrthread_park_spin(omrthread_t self, int64_t millis, intptr_t nanos, uintptr_t *sleptDuration, uintptr_t sleepTimeOverride)
{
	omrthread_library_t lib = self->library;
	intptr_t rc = 0;
	uintptr_t parkPolicy = lib->parkPolicy;

	if ((OMRTHREAD_PARK_POLICY_NONE != parkPolicy)) {
		uintptr_t count = 0;
		uintptr_t parkSleepTime = (0 != sleepTimeOverride) ? sleepTimeOverride : lib->parkSleepTime;
		uintptr_t parkSleepMultiplier = lib->parkSleepMultiplier;
		uintptr_t timeout = (millis * 1000) + (nanos / 1000);
		intptr_t totalSleepTime = 0;

#if defined(LINUX)
		/* experiment: P7 != 0 sets the timer slack (ns) of parking threads so usleep() overshoots less */
		if (0 != lib->parkAdaptP[7]) {
			static __thread uintptr_t slackApplied = 0;
			if (slackApplied != lib->parkAdaptP[7]) {
				prctl(PR_SET_TIMERSLACK, (unsigned long)lib->parkAdaptP[7], 0, 0, 0);
				slackApplied = lib->parkAdaptP[7];
			}
		}
#endif /* defined(LINUX) */

		if (OMRTHREAD_PARK_POLICY_SPIN == parkPolicy) {
			/* For now, spin is only supported if no timeout is specified. */
			if ((0 == millis) && (0 == nanos)) {
				count = lib->parkSpinCount;
			}
		} else if (OMRTHREAD_PARK_POLICY_SLEEP == parkPolicy) {
			count = lib->parkSleepCount;
		}

		for (uintptr_t i = 0; i < count; i++) {
			rc = omrthread_park_check_flags(self);
			if (0 != rc) {
				break;
			}
			if (OMRTHREAD_PARK_POLICY_SLEEP == parkPolicy) {
				useconds_t sleepTime = OMR_MIN(((i * parkSleepMultiplier) + 1) * parkSleepTime, 999999);
				totalSleepTime += sleepTime;
				if ((0 != lib->parkAdaptMode) || (0 != lib->parkAdaptDebug)) {
					uint64_t sleepStartNs = omrthread_park_now_ns();
					usleep(sleepTime);
					parkAdaptOversleep(lib, sleepTime, omrthread_park_now_ns() - sleepStartNs);
				} else {
					usleep(sleepTime);
				}
			} else if (OMRTHREAD_PARK_POLICY_SPIN == parkPolicy) {
				VM_AtomicSupport::yieldCPU();
			}

			if (timeout && (*sleptDuration >= timeout)) {
				rc = J9THREAD_TIMED_OUT;
				break;
			}
		}

		if (NULL != sleptDuration) {
			*sleptDuration = totalSleepTime;
		}
	}
	
	return rc;
}

/* ------------------------------------------------------------------------------------------------
 * Experimental adaptive park sleep.
 *
 * lib->parkAdaptMode selects how the sleep time used by omrthread_park_spin is derived:
 *   0 legacy: fixed parkSleepTime, gated by cpuUtilCache >= parkSleepCpuUtilThreshold
 *   1 potential hit rate EWMA   (P2 = low permille, P3 = high permille)
 *   2 wake-up latency EWMA, us  (P2 = low us,       P3 = high us)
 *   3 cpu utilisation (cache), %(P2 = low %,        P3 = high %)
 *   4 fixed parkSleepTime, never gated
 *   5 reserved
 *   6 number of other threads already inside park (depth), P2 = low depth, P3 = high depth (more parked -> shorter sleep)
 *   7 hazard rate rule on the histogram of park-entry-to-unpark times: keep extending the sleep window while the
 *     probability per us that the unpark arrives (given it has not yet) is at least 1/P8 (P8 = break-even us, default 500);
 *     window Wstar -> sleep time T = Wstar / parkSleepCount - P9 (timer slack allowance, default 50), clamped to [P1, P0]
 *   8 same as 7 but with a separate histogram per depth class (0, 1, 2+ other threads already parked)
 *  10 fast process cpu util (100ms sampling, EWMA), % (P2 = low %, default 60, P3 = high %, default 90)
 *  13 AIMD controller on the fast cpu util: T grows by P13 us per 100 ms while util >= P3 %, shrinks by 25 % while util < P2 % (P2=94, P3=97 default, P12 = T when starting from 0)
 *  12 run queue wait of our cpus from /proc/schedstat, avg runnable-but-waiting tasks per cpu in permille (P2 = low, default 100, P3 = high, default 1000)
 *  11 involuntary context switches per second per cpu (P2 = low, default 100, P3 = high, default 1000)
 *   9 oversleep EWMA, us: how much longer than requested usleep() took (= scheduling delay, grows with CPU contention);
 *     (P2 = low us, default 60, P3 = high us, default 200; P10 = EWMA shift, default 6)
 * The sleep time is linearly interpolated between P1 (min, us) and P0 (max, us; default parkSleepTime)
 * while the load metric moves from low to high.
 * P12 = minimum effective sleep time in us; a computed T below it becomes 0 (no sleep).
 * P4 = EWMA shift for hit rate (default 8), P5 = hit window in us (default P0*parkSleepCount), P6 = EWMA shift for wake latency (default 5),
 * P7 = timer slack in ns for sleeping threads (0 = leave default).
 * The hit rate is measured on the time between park entry and the unpark call (not the time we were away), so it does not depend on the sleep time.
 * lib->parkAdaptDebug != 0 writes per second statistics to /tmp/parkstats.<pid>.log
 * ------------------------------------------------------------------------------------------------ */

enum {
	PSTAT_PARKS = 0,
	PSTAT_TIMED,
	PSTAT_SPIN_HIT,
	PSTAT_BLOCKED,
	PSTAT_NOT_OK,
	PSTAT_SLEPT,
	PSTAT_SUM_T,
	PSTAT_OK,
	PSTAT_SUM_D,
	PSTAT_POT_HIT,
	PSTAT_WAKE_CNT,
	PSTAT_SUM_WAKE,
	PSTAT_UNPARK_NOTIFY,
	PSTAT_UNPARK_FLAG,
	PSTAT_HIST,	/* 10 buckets */
	PSTAT_HIST_END = PSTAT_HIST + 10,
	PSTAT_DEPTH_PARKS = PSTAT_HIST_END,	/* 8 buckets each: parks, blocked, sum of d (us), spin hits */
	PSTAT_DEPTH_BLOCKED = PSTAT_DEPTH_PARKS + 8,
	PSTAT_DEPTH_SUMD = PSTAT_DEPTH_BLOCKED + 8,
	PSTAT_DEPTH_HITS = PSTAT_DEPTH_SUMD + 8,
	PSTAT_SUM_OVER = PSTAT_DEPTH_HITS + 8,
	PSTAT_CNT_OVER,
	PSTAT_END
};

static const uint64_t parkHistBoundsUs[9] = { 10, 25, 50, 100, 200, 400, 800, 1600, 3200 };

uint64_t
omrthread_park_now_ns(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ((uint64_t)ts.tv_sec * 1000000000ULL) + (uint64_t)ts.tv_nsec;
}

static uintptr_t
parkAdaptInterpolate(intptr_t x, intptr_t lo, intptr_t hi, uintptr_t minV, uintptr_t maxV)
{
	if (x <= lo) {
		return minV;
	}
	if ((x >= hi) || (hi <= lo)) {
		return maxV;
	}
	return minV + (uintptr_t)(((intptr_t)(maxV - minV) * (x - lo)) / (hi - lo));
}

static const uintptr_t parkAdaptBinBoundsUs[17] = { 0, 10, 20, 30, 50, 75, 100, 150, 200, 300, 400, 600, 800, 1200, 1600, 2400, 3200 };
#define PARK_ADAPT_BINS 18

static uintptr_t
parkAdaptBin(uint64_t arriveUs)
{
	uintptr_t b = 0;
	while ((b < 16) && (arriveUs >= parkAdaptBinBoundsUs[b + 1])) {
		b++;
	}
	return b;
}

/* Hazard rate rule: the window is extended through bin k while P(arrival in bin k | not arrived before bin k)
 * per us is at least 1/Tb, i.e. count_k * Tb >= survivors_k * width_k.
 */
static void
parkAdaptComputeWindow(omrthread_library_t lib, uintptr_t cls)
{
	uintptr_t tb = (0 != lib->parkAdaptP[8]) ? lib->parkAdaptP[8] : 500;
	uintptr_t counts[PARK_ADAPT_BINS];
	uintptr_t survivors = 0;
	uintptr_t window = 0;
	int k = 0;

	for (k = 0; k < PARK_ADAPT_BINS; k++) {
		counts[k] = lib->parkAdaptHist[cls][k];
		survivors += counts[k];
	}
	if (survivors < 256) {
		lib->parkAdaptWindowUs[cls] = 0;
		return;
	}
	for (k = 0; k < 17; k++) {
		uintptr_t lo = parkAdaptBinBoundsUs[k];
		uintptr_t hi = (k < 16) ? parkAdaptBinBoundsUs[k + 1] : 4800;
		if ((counts[k] * tb) >= (survivors * (hi - lo))) {
			window = hi;
			survivors -= counts[k];
		} else {
			break;
		}
	}
	lib->parkAdaptWindowUs[cls] = (0 != window) ? window : 1;
}

static void
parkAdaptHistAdd(omrthread_library_t lib, uintptr_t cls, uint64_t arriveUs)
{
	uintptr_t n;
	__atomic_fetch_add(&lib->parkAdaptHist[cls][parkAdaptBin(arriveUs)], 1, __ATOMIC_RELAXED);
	n = __atomic_add_fetch(&lib->parkAdaptSamples[cls], 1, __ATOMIC_RELAXED);
	if (0 == (n & 511)) {
		parkAdaptComputeWindow(lib, cls);
		if (0 == (n & 4095)) {
			int k = 0;
			for (k = 0; k < PARK_ADAPT_BINS; k++) {
				lib->parkAdaptHist[cls][k] = lib->parkAdaptHist[cls][k] >> 1;
			}
		}
	}
}

/* Fast load sampler: process cpu utilisation and involuntary context switch rate, refreshed every P11 ms (default 100). */
static void
parkAdaptSampleLoad(omrthread_library_t lib, uint64_t nowNs)
{
	static uintptr_t ncpu = 0;
	static cpu_set_t cpus;
	uint64_t last = lib->parkAdaptFastNs;
	uint64_t intervalNs = ((0 != lib->parkAdaptP[11]) ? lib->parkAdaptP[11] : 100) * 1000000ULL;

	if ((nowNs - last) < intervalNs) {
		return;
	}
	if (!__sync_bool_compare_and_swap(&lib->parkAdaptFastNs, last, nowNs)) {
		return;
	}
	{
		struct timespec ts;
		struct rusage ru;
		uint64_t cpuNs = 0;
		uintptr_t ivcs = 0;

		if (0 == ncpu) {
			ncpu = 1;
			CPU_ZERO(&cpus);
			CPU_SET(0, &cpus);
			if (0 == sched_getaffinity(0, sizeof(cpus), &cpus)) {
				ncpu = (uintptr_t)CPU_COUNT(&cpus);
			}
		}
		clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
		cpuNs = ((uint64_t)ts.tv_sec * 1000000000ULL) + (uint64_t)ts.tv_nsec;
		getrusage(RUSAGE_SELF, &ru);
		ivcs = (uintptr_t)ru.ru_nivcsw;
		if (0 != last) {
			uint64_t dWall = nowNs - last;
			intptr_t util = (intptr_t)(((cpuNs - lib->parkAdaptFastCpuNs) * 1000ULL) / (dWall * ncpu));
			intptr_t iv = (intptr_t)(((uint64_t)(ivcs - lib->parkAdaptFastIvcs) * 1000000000ULL) / (dWall * ncpu));
			intptr_t eu = (intptr_t)lib->parkAdaptFastUtil;
			intptr_t ei = (intptr_t)lib->parkAdaptFastIvRate;
			eu += ((util - eu) >> 2);
			ei += ((iv - ei) >> 2);
			lib->parkAdaptFastUtil = (uintptr_t)eu;
			lib->parkAdaptFastIvRate = (uintptr_t)ei;
			if (13 == lib->parkAdaptMode) {
				/* AIMD controller: the longest sleep that still keeps the cpus saturated.
				 * util >= P3 (default 97 %): sleeping is free, lengthen by P13 us (default 25) up to P0 (jump from 0 to P12)
				 * util <  P2 (default 94 %): cpus start to idle because of the sleep, cut T by 25 % (to 0 below P12) */
				uintptr_t *p = lib->parkAdaptP;
				intptr_t u = eu / 10;
				uintptr_t cur = lib->parkAdaptSleepTime;
				uintptr_t tmax = (0 != p[0]) ? p[0] : lib->parkSleepTime;
				uintptr_t tmin = (0 != p[12]) ? p[12] : 50;
				uintptr_t step = (0 != p[13]) ? p[13] : 25;
				if (u >= (intptr_t)((0 != p[3]) ? p[3] : 97)) {
					cur = (0 == cur) ? tmin : (cur + step);
					if (cur > tmax) {
						cur = tmax;
					}
				} else if (u < (intptr_t)((0 != p[2]) ? p[2] : 94)) {
					cur = (cur * 3) / 4;
					if (cur < tmin) {
						cur = 0;
					}
				}
				lib->parkAdaptSleepTime = cur;
			}
		}
		lib->parkAdaptFastCpuNs = cpuNs;
		lib->parkAdaptFastIvcs = ivcs;

		/* run queue delay of our cpus from /proc/schedstat: "cpuN a1 .. a9", a8 = total run delay in ns */
		{
			FILE *f = fopen("/proc/schedstat", "r");
			if (NULL != f) {
				char line[512];
				uint64_t sum = 0;
				while (NULL != fgets(line, sizeof(line), f)) {
					unsigned int n = 0;
					unsigned long long a[9];
					if ((0 == strncmp(line, "cpu", 3)) && (10 == sscanf(line, "cpu%u %llu %llu %llu %llu %llu %llu %llu %llu %llu", &n,
							&a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &a[6], &a[7], &a[8]))) {
						if ((n < CPU_SETSIZE) && CPU_ISSET(n, &cpus)) {
							sum += a[7];
						}
					}
				}
				fclose(f);
				if (0 != last) {
					uint64_t dWall = nowNs - last;
					intptr_t rq = (intptr_t)(((sum - lib->parkAdaptFastRunDelay) * 1000ULL) / (dWall * ncpu));
					intptr_t er = (intptr_t)lib->parkAdaptFastRq;
					er += ((rq - er) >> 2);
					lib->parkAdaptFastRq = (uintptr_t)er;
				}
				lib->parkAdaptFastRunDelay = sum;
			}
		}
	}
}

uintptr_t
omrthread_park_adapt_sleep_time(omrthread_library_t lib, uintptr_t depth)
{
	uintptr_t *p = lib->parkAdaptP;
	uintptr_t tmax = (0 != p[0]) ? p[0] : lib->parkSleepTime;
	uintptr_t tmin = p[1];
	uintptr_t t = tmax;

	if (tmin > tmax) {
		tmin = tmax;
	}
	switch (lib->parkAdaptMode) {
	case 1:
		t = parkAdaptInterpolate((intptr_t)lib->parkAdaptEwma0, (0 != p[2]) ? p[2] : 100, (0 != p[3]) ? p[3] : 600, tmin, tmax);
		break;
	case 2:
		t = parkAdaptInterpolate((intptr_t)(lib->parkAdaptEwma1 >> 4), (0 != p[2]) ? p[2] : 20, (0 != p[3]) ? p[3] : 200, tmin, tmax);
		break;
	case 3:
		t = parkAdaptInterpolate((intptr_t)lib->cpuUtilCache, (0 != p[2]) ? p[2] : 50, (0 != p[3]) ? p[3] : 90, tmin, tmax);
		break;
	case 10:
		t = parkAdaptInterpolate((intptr_t)(lib->parkAdaptFastUtil / 10), (0 != p[2]) ? p[2] : 60, (0 != p[3]) ? p[3] : 90, tmin, tmax);
		break;
	case 13:
		t = lib->parkAdaptSleepTime;
		break;
	case 12:
		t = parkAdaptInterpolate((intptr_t)lib->parkAdaptFastRq, (0 != p[2]) ? p[2] : 100, (0 != p[3]) ? p[3] : 1000, tmin, tmax);
		break;
	case 11:
		t = parkAdaptInterpolate((intptr_t)lib->parkAdaptFastIvRate, (0 != p[2]) ? p[2] : 100, (0 != p[3]) ? p[3] : 1000, tmin, tmax);
		break;
	case 9:
		t = parkAdaptInterpolate((intptr_t)(lib->parkAdaptEwma2 >> 4), (0 != p[2]) ? p[2] : 60, (0 != p[3]) ? p[3] : 200, tmin, tmax);
		break;
	case 6:
		t = parkAdaptInterpolate(-(intptr_t)depth, -(intptr_t)((0 != p[3]) ? p[3] : 4), -(intptr_t)p[2], tmin, tmax);
		break;
	case 7:
	case 8: {
		uintptr_t cls = (7 == lib->parkAdaptMode) ? 0 : (1 + ((depth > 2) ? 2 : depth));
		uintptr_t w = lib->parkAdaptWindowUs[cls];
		uintptr_t count = (0 != lib->parkSleepCount) ? lib->parkSleepCount : 1;
		uintptr_t slack = (0 != p[9]) ? p[9] : 50;
		if (0 != w) {
			uintptr_t per = w / count;
			t = (per > slack) ? (per - slack) : 0;
			if (t > tmax) {
				t = tmax;
			}
			if (t < tmin) {
				t = tmin;
			}
		}
		break;
	}
	default:
		break;
	}
	/* P12: sleeps shorter than this are not worth it (the timer slack alone is ~50us), do not sleep at all */
	if (t < p[12]) {
		t = 0;
	}
	return t;
}

static void
parkAdaptOversleep(omrthread_library_t lib, uintptr_t requestedUs, uint64_t elapsedNs)
{
	uint64_t elapsedUs = elapsedNs / 1000;
	uintptr_t over = (elapsedUs > requestedUs) ? (uintptr_t)(elapsedUs - requestedUs) : 0;
	uintptr_t shift = (0 != lib->parkAdaptP[10]) ? lib->parkAdaptP[10] : 6;
	intptr_t e2 = (intptr_t)lib->parkAdaptEwma2;

	e2 += ((((intptr_t)over * 16) - e2) >> shift);
	lib->parkAdaptEwma2 = (uintptr_t)e2;
	if (0 != lib->parkAdaptDebug) {
		__atomic_fetch_add(&lib->parkStat[PSTAT_SUM_OVER], over, __ATOMIC_RELAXED);
		__atomic_fetch_add(&lib->parkStat[PSTAT_CNT_OVER], 1, __ATOMIC_RELAXED);
	}
}

void
omrthread_park_adapt_count_unpark(omrthread_library_t lib, BOOLEAN notified)
{
	__atomic_fetch_add(&lib->parkStat[notified ? PSTAT_UNPARK_NOTIFY : PSTAT_UNPARK_FLAG], 1, __ATOMIC_RELAXED);
}

static void
parkAdaptEmitLog(omrthread_library_t lib, uint64_t nowNs)
{
	static FILE *logFile = NULL;
	static uint64_t startNs = 0;
	uintptr_t s[PSTAT_END];
	int i = 0;

	if (NULL == logFile) {
		char name[64];
		snprintf(name, sizeof(name), "/tmp/parkstats.%d.log", (int)getpid());
		logFile = fopen(name, "w");
		if (NULL == logFile) {
			return;
		}
		startNs = nowNs;
	}
	for (i = 0; i < PSTAT_END; i++) {
		s[i] = __atomic_exchange_n(&lib->parkStat[i], 0, __ATOMIC_RELAXED);
	}
	uintptr_t ok = s[PSTAT_OK] ? s[PSTAT_OK] : 1;
	uintptr_t slept = s[PSTAT_SLEPT] ? s[PSTAT_SLEPT] : 1;
	uintptr_t wake = s[PSTAT_WAKE_CNT] ? s[PSTAT_WAKE_CNT] : 1;
	fprintf(logFile,
			"t=%lu parks=%lu timed=%lu slept=%lu spinHit=%lu blocked=%lu notOk=%lu pot=%lu avgT=%lu avgD=%lu avgWake=%lu "
			"unparkNotify=%lu unparkFlag=%lu ewmaHit=%lu ewmaWake=%lu util=%lu fu=%lu iv=%lu rq=%lu hist=",
			(unsigned long)((nowNs - startNs) / 1000000000ULL),
			(unsigned long)s[PSTAT_PARKS], (unsigned long)s[PSTAT_TIMED], (unsigned long)s[PSTAT_SLEPT],
			(unsigned long)s[PSTAT_SPIN_HIT], (unsigned long)s[PSTAT_BLOCKED], (unsigned long)s[PSTAT_NOT_OK],
			(unsigned long)s[PSTAT_POT_HIT], (unsigned long)(s[PSTAT_SUM_T] / slept), (unsigned long)(s[PSTAT_SUM_D] / ok),
			(unsigned long)(s[PSTAT_SUM_WAKE] / wake), (unsigned long)s[PSTAT_UNPARK_NOTIFY], (unsigned long)s[PSTAT_UNPARK_FLAG],
			(unsigned long)lib->parkAdaptEwma0, (unsigned long)(lib->parkAdaptEwma1 >> 4), (unsigned long)lib->cpuUtilCache,
			(unsigned long)(lib->parkAdaptFastUtil / 10), (unsigned long)lib->parkAdaptFastIvRate, (unsigned long)lib->parkAdaptFastRq);
	for (i = 0; i < 10; i++) {
		fprintf(logFile, "%lu%s", (unsigned long)s[PSTAT_HIST + i], (9 == i) ? " dep=" : ",");
	}
	for (i = 0; i < 8; i++) {
		fprintf(logFile, "%lu/%lu/%lu/%lu%s", (unsigned long)s[PSTAT_DEPTH_PARKS + i], (unsigned long)s[PSTAT_DEPTH_BLOCKED + i],
				(unsigned long)s[PSTAT_DEPTH_SUMD + i], (unsigned long)s[PSTAT_DEPTH_HITS + i], (7 == i) ? " win=" : ",");
	}
	fprintf(logFile, "%lu,%lu,%lu,%lu over=%lu,%lu ah=", (unsigned long)lib->parkAdaptWindowUs[0], (unsigned long)lib->parkAdaptWindowUs[1],
			(unsigned long)lib->parkAdaptWindowUs[2], (unsigned long)lib->parkAdaptWindowUs[3],
			(unsigned long)(s[PSTAT_SUM_OVER] / (s[PSTAT_CNT_OVER] ? s[PSTAT_CNT_OVER] : 1)), (unsigned long)(lib->parkAdaptEwma2 >> 4));
	for (i = 0; i < PARK_ADAPT_BINS; i++) {
		fprintf(logFile, "%lu%s", (unsigned long)lib->parkAdaptHist[0][i], (PARK_ADAPT_BINS - 1 == i) ? "\n" : ",");
	}
	fflush(logFile);
}

void
omrthread_park_adapt_record(omrthread_library_t lib, intptr_t rc, intptr_t spinRc, BOOLEAN blocked, BOOLEAN timed,
		uintptr_t sleepTimeUsed, uint64_t startNs, uint64_t endNs, uint64_t unparkNs, uintptr_t depth)
{
	uintptr_t *p = lib->parkAdaptP;
	uint64_t dNs = endNs - startNs;
	BOOLEAN ok = (0 == rc);
	/* time from park entry to the unpark call, independent of how long we slept/blocked (0 if unparked before park) */
	uint64_t arriveNs = ((0 != unparkNs) && ok) ? ((unparkNs > startNs) ? (unparkNs - startNs) : 0) : dNs;
	uintptr_t windowUs = (0 != p[5]) ? p[5] : (((0 != p[0]) ? p[0] : lib->parkSleepTime) * lib->parkSleepCount);

	parkAdaptSampleLoad(lib, endNs);

	if (ok && (0 != lib->parkAdaptMode) && (lib->parkAdaptMode >= 7)) {
		parkAdaptHistAdd(lib, 0, arriveNs / 1000);
		parkAdaptHistAdd(lib, 1 + ((depth > 2) ? 2 : depth), arriveNs / 1000);
	} else if (ok && (0 != lib->parkAdaptDebug)) {
		parkAdaptHistAdd(lib, 0, arriveNs / 1000);
		parkAdaptHistAdd(lib, 1 + ((depth > 2) ? 2 : depth), arriveNs / 1000);
	}

	if (ok) {
		BOOLEAN potHit = (arriveNs <= (windowUs * 1000ULL));
		/* hit rate EWMA in permille */
		uintptr_t shift = (0 != p[4]) ? p[4] : 8;
		intptr_t e0 = (intptr_t)lib->parkAdaptEwma0;
		e0 += (((potHit ? 1000 : 0) - e0) >> shift);
		lib->parkAdaptEwma0 = (uintptr_t)e0;
		if (blocked && (0 != unparkNs) && (endNs > unparkNs)) {
			/* wake-up latency EWMA, 1/16 us units */
			uintptr_t shift1 = (0 != p[6]) ? p[6] : 5;
			intptr_t e1 = (intptr_t)lib->parkAdaptEwma1;
			e1 += ((((intptr_t)((endNs - unparkNs) / 1000) * 16) - e1) >> shift1);
			lib->parkAdaptEwma1 = (uintptr_t)e1;
		}
	}

	if (0 != lib->parkAdaptDebug) {
		volatile uintptr_t *st = lib->parkStat;
		__atomic_fetch_add(&st[PSTAT_PARKS], 1, __ATOMIC_RELAXED);
		if (timed) {
			__atomic_fetch_add(&st[PSTAT_TIMED], 1, __ATOMIC_RELAXED);
		}
		if (0 != sleepTimeUsed) {
			__atomic_fetch_add(&st[PSTAT_SLEPT], 1, __ATOMIC_RELAXED);
			__atomic_fetch_add(&st[PSTAT_SUM_T], sleepTimeUsed, __ATOMIC_RELAXED);
		}
		if (J9THREAD_UNPARKED == spinRc) {
			__atomic_fetch_add(&st[PSTAT_SPIN_HIT], 1, __ATOMIC_RELAXED);
		}
		if (blocked) {
			__atomic_fetch_add(&st[PSTAT_BLOCKED], 1, __ATOMIC_RELAXED);
		}
		if (!ok) {
			__atomic_fetch_add(&st[PSTAT_NOT_OK], 1, __ATOMIC_RELAXED);
		} else {
			uint64_t dUs = arriveNs / 1000;
			int b = 0;
			__atomic_fetch_add(&st[PSTAT_OK], 1, __ATOMIC_RELAXED);
			__atomic_fetch_add(&st[PSTAT_SUM_D], (uintptr_t)(dNs / 1000), __ATOMIC_RELAXED);
			if (arriveNs <= (windowUs * 1000ULL)) {
				__atomic_fetch_add(&st[PSTAT_POT_HIT], 1, __ATOMIC_RELAXED);
			}
			while ((b < 9) && (dUs >= parkHistBoundsUs[b])) {
				b++;
			}
			__atomic_fetch_add(&st[PSTAT_HIST + b], 1, __ATOMIC_RELAXED);
			if (blocked && (0 != unparkNs) && (endNs > unparkNs)) {
				__atomic_fetch_add(&st[PSTAT_WAKE_CNT], 1, __ATOMIC_RELAXED);
				__atomic_fetch_add(&st[PSTAT_SUM_WAKE], (uintptr_t)((endNs - unparkNs) / 1000), __ATOMIC_RELAXED);
			}
		}
		{
			uintptr_t db = (depth > 7) ? 7 : depth;
			__atomic_fetch_add(&st[PSTAT_DEPTH_PARKS + db], 1, __ATOMIC_RELAXED);
			if (blocked) {
				__atomic_fetch_add(&st[PSTAT_DEPTH_BLOCKED + db], 1, __ATOMIC_RELAXED);
			}
			if (J9THREAD_UNPARKED == spinRc) {
				__atomic_fetch_add(&st[PSTAT_DEPTH_HITS + db], 1, __ATOMIC_RELAXED);
			}
			__atomic_fetch_add(&st[PSTAT_DEPTH_SUMD + db], (uintptr_t)(dNs / 1000), __ATOMIC_RELAXED);
		}
		uint64_t last = lib->parkAdaptLastLogNs;
		if ((endNs - last) >= 1000000000ULL) {
			if (__sync_bool_compare_and_swap(&lib->parkAdaptLastLogNs, last, endNs)) {
				if (0 != last) {
					parkAdaptEmitLog(lib, endNs);
				}
			}
		}
	}
}
#endif /* defined(OMR_THR_YIELD_ALG) */

}
