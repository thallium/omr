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

#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sched.h>
#if defined(LINUX)
#include <sys/prctl.h>
#endif /* defined(LINUX) */

#include "AtomicSupport.hpp"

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
		omrthread_yield_new(spinCount3Init - spinCount3);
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
			omrthread_yield_new(spinCount3Init - spinCount3);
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
/**
 * Helper function to be called by omrthread_park to spin or sleep the current thread before waiting
 * on the condition variable.
 *
 * @param[in] self the current omrthread_t
 * @param[in] millis millis argument of the calling omrthread_park
 * @param[in] nanos nanos argument of the calling omrthread_park
 * @param[out] sleptDuration the elapsed time of sleep when sleep count is exhausted or the thread
 * is unparked
 *
 * @return 0 if the thread hasn't been unparked or timed out after spinning or sleeping
 * J9THREAD_INTERRUPTED if the thread was interrupted while parked<br>
 * J9THREAD_PRIORITY_INTERRUPTED if the thread was priority interrupted or aborted while parked<br>
 * J9THREAD_TIMED_OUT if the timeout expired<br>
 * J9THREAD_UNPARKED if the thread has been unparked. Note: this return value is only for internal
 * use and should not be returned by omrthread_park
 */
intptr_t
omrthread_park_spin(omrthread_t self, int64_t millis, intptr_t nanos, uintptr_t *sleptDuration)
{
	omrthread_library_t lib = self->library;
	intptr_t rc = 0;
	uintptr_t parkPolicy = lib->parkPolicy;

	if ((OMRTHREAD_PARK_POLICY_NONE != parkPolicy)) {
		uintptr_t count = 0;
		uintptr_t parkSleepTime = lib->parkSleepTime;
		uintptr_t parkSleepMultiplier = lib->parkSleepMultiplier;
		uintptr_t timeout = (millis * 1000) + (nanos / 1000);
		intptr_t totalSleepTime = 0;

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
				usleep(sleepTime);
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
 * Experimental adaptive monitor-enter yield (-Xthr:yieldAlgorithm=5).
 *
 * omrthread_yield_new() is called by every monitor-enter spin loop after its spinCount2 iterations.
 * The legacy algorithms either sched_yield() or usleep(yieldUsleepMultiplier) (algorithm 4: only above a
 * cached cpu util threshold). Algorithm 5 sleeps for lib->yieldAdaptSleepTime microseconds, 0 = sched_yield().
 * yieldAdaptMode selects how that time is derived:
 *   0 static: yieldUsleepMultiplier
 *   1 AIMD on the fast process cpu util (100 ms samples, EWMA): the longest sleep that keeps the cpus saturated.
 *     util >= P3 % (98): T += P13 us (25), up to P0 (500); starts at P12 (60) when T was 0
 *     util <  P2 % (96): T = T * P14 / 100 (75), below P12 -> P10 (floor, default 0 = sched_yield)
 *   2 proportional on the run queue wait of our cpus (/proc/schedstat run_delay, permille = avg number of runnable-but-waiting
 *     tasks per cpu): T = P0 * (rq - P2) / (P3 - P2), clamped to [0, P0] (P2 = 300, P3 = 1500, P0 = 500), below P12 -> 0
 *   3 proportional-integral on util: every sample T += P13 * (util% - P3) us (P13 = 10, P3 = 98), clamped to [-P12, P0], T < P12 -> sched_yield
 *   4 hill climbing on goodput: the rate of read+write syscalls of the process (/proc/self/io syscr+syscw, proportional to the
 *     request rate of a network backend) is measured per epoch (P11 ms, default 400). The sleep time is a level of the ladder
 *     {0, 50, 100, 200, 300, 500, 800} us (capped by P0). Cycle = P14 (3) epochs at the current level, then one probe epoch at the
 *     neighbouring level (direction alternates after a rejected probe). Probe up is accepted when its rate beats the mean of the
 *     last two base epochs by more than P2 % (5); probe down is accepted unless it is worse by more than P3 % (3).
 *   5 mode 4 plus a cpu util gate: while the smoothed process util is below P4 % (90) the level is forced to 0 (sched_yield)
 * P9 = timer slack of the sleeping threads in us (0 = kernel default)
 * P11 = sampling interval in ms (100)
 * yieldAdaptDebug != 0 writes one line per second to /tmp/yieldstats.<pid>.log
 * ------------------------------------------------------------------------------------------------ */

enum {
	YSTAT_YIELDS = 0,
	YSTAT_SLEEPS,
	YSTAT_SUM_T,
	YSTAT_SUM_SLEPT_NS,
	YSTAT_SCHED,
	YSTAT_SUM_SCHED_NS,
	YSTAT_SCHED_FAST,
	YSTAT_END
};

#if defined(LINUX)

static uint64_t
yieldAdaptNowNs(clockid_t clock)
{
	struct timespec ts;
	clock_gettime(clock, &ts);
	return ((uint64_t)ts.tv_sec * 1000000000ULL) + (uint64_t)ts.tv_nsec;
}

static void
yieldAdaptEmitLog(omrthread_library_t lib, uint64_t nowNs, uintptr_t ncpu)
{
	static FILE *logFile = NULL;
	static uint64_t startNs = 0;
	uintptr_t s[YSTAT_END];
	int i = 0;

	if (NULL == logFile) {
		char name[64];
		snprintf(name, sizeof(name), "/tmp/yieldstats.%d.log", (int)getpid());
		logFile = fopen(name, "w");
		if (NULL == logFile) {
			return;
		}
		startNs = nowNs;
	}
	for (i = 0; i < YSTAT_END; i++) {
		s[i] = __atomic_exchange_n(&lib->yieldStat[i], 0, __ATOMIC_RELAXED);
	}
	uintptr_t sleeps = s[YSTAT_SLEEPS] ? s[YSTAT_SLEEPS] : 1;
	uintptr_t sched = s[YSTAT_SCHED] ? s[YSTAT_SCHED] : 1;
	fprintf(logFile, "ts=%lu t=%lu yields=%lu sleeps=%lu avgT=%lu avgSlept=%lu sched=%lu avgSchedNs=%lu schedFast=%lu T=%lu fu=%lu rq=%lu ncpu=%lu J=%lu lvl=%lu\n",
			(unsigned long)time(NULL), (unsigned long)((nowNs - startNs) / 1000000000ULL),
			(unsigned long)s[YSTAT_YIELDS], (unsigned long)s[YSTAT_SLEEPS],
			(unsigned long)(s[YSTAT_SUM_T] / sleeps), (unsigned long)(s[YSTAT_SUM_SLEPT_NS] / 1000 / sleeps),
			(unsigned long)s[YSTAT_SCHED], (unsigned long)(s[YSTAT_SUM_SCHED_NS] / sched), (unsigned long)s[YSTAT_SCHED_FAST],
			(unsigned long)lib->yieldAdaptSleepTime, (unsigned long)(lib->yieldAdaptUtil / 10), (unsigned long)lib->yieldAdaptRq,
			(unsigned long)ncpu, (unsigned long)lib->yieldAdaptAux[3], (unsigned long)lib->yieldAdaptAux[0]);
	fflush(logFile);
}

static uint64_t
yieldAdaptReadSyscalls(void)
{
	uint64_t sum = 0;
	FILE *f = fopen("/proc/self/io", "r");

	if (NULL != f) {
		char line[128];
		unsigned long long v = 0;
		while (NULL != fgets(line, sizeof(line), f)) {
			if ((1 == sscanf(line, "syscr: %llu", &v)) || (1 == sscanf(line, "syscw: %llu", &v))) {
				sum += v;
			}
		}
		fclose(f);
	}
	return sum;
}

#define YIELD_ADAPT_LEVELS 7
static const uintptr_t yieldAdaptLadder[YIELD_ADAPT_LEVELS] = { 0, 50, 100, 200, 300, 500, 800 };

/* Mode 4 state machine, one call per finished epoch. Aux: 0 level, 1 phase (epoch currently running), 2 dir (1 = up),
 * 3 last rate, 4/5 last two base epoch rates, 6 previous syscall count. */
static void
yieldAdaptHillClimb(omrthread_library_t lib, uint64_t dWall, uint64_t intervalNs)
{
	uintptr_t *p = lib->yieldAdaptP;
	uint64_t io = yieldAdaptReadSyscalls();
	uint64_t prevIo = lib->yieldAdaptAux[6];
	uintptr_t base = (0 != p[14]) ? p[14] : 3;
	uintptr_t gate = (0 != p[4]) ? p[4] : ((5 == lib->yieldAdaptMode) ? 90 : 0);
	uintptr_t marginUp = (0 != p[2]) ? p[2] : 5;
	uintptr_t marginDown = (0 != p[3]) ? p[3] : 3;
	uintptr_t maxLevel = YIELD_ADAPT_LEVELS - 1;
	uintptr_t level = lib->yieldAdaptAux[0];
	uintptr_t phase = lib->yieldAdaptAux[1];
	uintptr_t dir = lib->yieldAdaptAux[2];
	uint64_t rate = 0;
	uintptr_t probeLevel = level;
	uintptr_t next = 0;

	lib->yieldAdaptAux[6] = (uintptr_t)io;
	if ((uintptr_t)(lib->yieldAdaptUtil / 10) < gate) {
		/* the cpus are not busy: a sleeping yield can only add latency, stay at sched_yield and restart the cycle */
		lib->yieldAdaptAux[0] = 0;
		lib->yieldAdaptAux[1] = 0;
		lib->yieldAdaptAux[2] = 1;
		lib->yieldAdaptSleepTime = 0;
		return;
	}
	if ((0 == prevIo) || (dWall > (3 * intervalNs))) {
		/* first epoch or a long gap: restart the cycle */
		lib->yieldAdaptAux[1] = 0;
		lib->yieldAdaptSleepTime = yieldAdaptLadder[level];
		return;
	}
	rate = ((uint64_t)(io - prevIo) * 1000000000ULL) / dWall;
	lib->yieldAdaptAux[3] = (uintptr_t)rate;
	if ((0 != p[0]) && (p[0] >= yieldAdaptLadder[1])) {
		while ((maxLevel > 0) && (yieldAdaptLadder[maxLevel] > p[0])) {
			maxLevel -= 1;
		}
	}
	if (phase < base) {
		/* a base epoch finished */
		lib->yieldAdaptAux[4] = lib->yieldAdaptAux[5];
		lib->yieldAdaptAux[5] = (uintptr_t)rate;
		phase += 1;
	} else {
		/* the probe epoch finished */
		uintptr_t ref = (lib->yieldAdaptAux[4] + lib->yieldAdaptAux[5]) / 2;
		uintptr_t pl = (0 != dir) ? (level + 1) : (level - 1);
		bool accept = false;

		if ((0 != dir) ? (level >= maxLevel) : (0 == level)) {
			/* no neighbour in that direction, turn around */
			dir = !dir;
		} else {
			if (0 != dir) {
				accept = (rate * 100) > ((uint64_t)ref * (100 + marginUp));
			} else {
				accept = (rate * 100) >= ((uint64_t)ref * (100 - marginDown));
			}
			if (accept) {
				level = pl;
				/* the probe epoch already ran at the new level: it counts as the first base epoch */
				lib->yieldAdaptAux[4] = (uintptr_t)rate;
				lib->yieldAdaptAux[5] = (uintptr_t)rate;
				phase = base - 1;
			} else {
				dir = !dir;
				phase = 0;
			}
		}
		if (!accept) {
			phase = 0;
		}
	}
	/* level for the epoch that starts now */
	next = level;
	if (phase >= base) {
		if (0 != dir) {
			next = (level < maxLevel) ? (level + 1) : level;
		} else {
			next = (level > 0) ? (level - 1) : level;
		}
	}
	probeLevel = next;
	lib->yieldAdaptAux[0] = level;
	lib->yieldAdaptAux[1] = phase;
	lib->yieldAdaptAux[2] = dir;
	lib->yieldAdaptSleepTime = yieldAdaptLadder[probeLevel];
}

/* Load sampler, run by whichever thread yields first after the interval has elapsed. */
static void
yieldAdaptSample(omrthread_library_t lib, uint64_t nowNs)
{
	static uintptr_t ncpu = 0;
	static cpu_set_t cpus;
	uint64_t last = lib->yieldAdaptSampleNs;
	uint64_t intervalNs = ((0 != lib->yieldAdaptP[11]) ? lib->yieldAdaptP[11] : (((4 == lib->yieldAdaptMode) || (5 == lib->yieldAdaptMode)) ? 400 : 100)) * 1000000ULL;

	if ((nowNs - last) < intervalNs) {
		return;
	}
	if (!__sync_bool_compare_and_swap(&lib->yieldAdaptSampleNs, last, nowNs)) {
		return;
	}
	if (0 == ncpu) {
		uintptr_t n = 1;
		CPU_ZERO(&cpus);
		CPU_SET(0, &cpus);
		if (0 == sched_getaffinity(0, sizeof(cpus), &cpus)) {
			n = (uintptr_t)CPU_COUNT(&cpus);
		}
		ncpu = n;
	}
	{
		uint64_t cpuNs = yieldAdaptNowNs(CLOCK_PROCESS_CPUTIME_ID);
		if (0 != last) {
			uint64_t dWall = nowNs - last;
			intptr_t util = (intptr_t)(((cpuNs - lib->yieldAdaptCpuNs) * 1000ULL) / (dWall * ncpu));
			intptr_t eu = (intptr_t)lib->yieldAdaptUtil;
			eu += ((util - eu) >> 2);
			lib->yieldAdaptUtil = (uintptr_t)eu;
			if ((4 == lib->yieldAdaptMode) || (5 == lib->yieldAdaptMode)) {
				yieldAdaptHillClimb(lib, dWall, intervalNs);
			} else if (1 == lib->yieldAdaptMode) {
				uintptr_t *p = lib->yieldAdaptP;
				intptr_t u = eu / 10;
				uintptr_t cur = lib->yieldAdaptSleepTime;
				uintptr_t tmax = (0 != p[0]) ? p[0] : 500;
				uintptr_t tmin = (0 != p[12]) ? p[12] : 60;
				uintptr_t step = (0 != p[13]) ? p[13] : 25;
				uintptr_t floorT = p[10];
				if (u >= (intptr_t)((0 != p[3]) ? p[3] : 98)) {
					cur = (cur < tmin) ? tmin : (cur + step);
					if (cur > tmax) {
						cur = tmax;
					}
				} else if (u < (intptr_t)((0 != p[2]) ? p[2] : 96)) {
					cur = (cur * ((0 != p[14]) ? p[14] : 75)) / 100;
					if (cur < tmin) {
						cur = floorT;
					}
				}
				if (cur < floorT) {
					cur = floorT;
				}
				lib->yieldAdaptSleepTime = cur;
			} else if (8 == lib->yieldAdaptMode) {
				/* manual control for experiments: the sleep time in us is read from /tmp/yieldT */
				FILE *tf = fopen("/tmp/yieldT", "r");
				if (NULL != tf) {
					unsigned long v = 0;
					if (1 == fscanf(tf, "%lu", &v)) {
						lib->yieldAdaptSleepTime = (uintptr_t)v;
					}
					fclose(tf);
				}
			} else if (3 == lib->yieldAdaptMode) {
				uintptr_t *p = lib->yieldAdaptP;
				intptr_t u = eu / 10;
				intptr_t raw = (intptr_t)lib->yieldAdaptAux[0];
				intptr_t tmax = (0 != p[0]) ? (intptr_t)p[0] : 500;
				intptr_t tmin = (0 != p[12]) ? (intptr_t)p[12] : 60;
				intptr_t gain = (0 != p[13]) ? (intptr_t)p[13] : 10;
				intptr_t target = (0 != p[3]) ? (intptr_t)p[3] : 98;
				raw += gain * (u - target);
				if (raw > tmax) {
					raw = tmax;
				} else if (raw < -tmin) {
					raw = -tmin;
				}
				lib->yieldAdaptAux[0] = (uintptr_t)raw;
				lib->yieldAdaptSleepTime = (raw >= tmin) ? (uintptr_t)raw : 0;
			}
		}
		lib->yieldAdaptCpuNs = cpuNs;
	}
	if ((0 != lib->yieldAdaptDebug) || (2 == lib->yieldAdaptMode)) {
		/* run queue delay of our cpus from /proc/schedstat: "cpuN a1 .. a9", a8 = total run delay in ns */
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
				intptr_t rq = (intptr_t)(((sum - lib->yieldAdaptRunDelay) * 1000ULL) / (dWall * ncpu));
				intptr_t er = (intptr_t)lib->yieldAdaptRq;
				er += ((rq - er) >> 2);
				lib->yieldAdaptRq = (uintptr_t)er;
				if (2 == lib->yieldAdaptMode) {
					uintptr_t *p = lib->yieldAdaptP;
					intptr_t lo = (0 != p[2]) ? (intptr_t)p[2] : 300;
					intptr_t hi = (0 != p[3]) ? (intptr_t)p[3] : 1500;
					intptr_t tmax = (0 != p[0]) ? (intptr_t)p[0] : 500;
					intptr_t tmin = (0 != p[12]) ? (intptr_t)p[12] : 60;
					intptr_t t = 0;
					if (er >= hi) {
						t = tmax;
					} else if (er > lo) {
						t = (tmax * (er - lo)) / (hi - lo);
					}
					lib->yieldAdaptSleepTime = (t >= tmin) ? (uintptr_t)t : 0;
				}
			}
			lib->yieldAdaptRunDelay = sum;
		}
		if ((0 != lib->yieldAdaptDebug) && ((nowNs - lib->yieldAdaptLastLogNs) >= 1000000000ULL)) {
			lib->yieldAdaptLastLogNs = nowNs;
			yieldAdaptEmitLog(lib, nowNs, ncpu);
		}
	}
}

#endif /* defined(LINUX) */

/* Mode 6: per-wait escalation. The number of yield rounds this thread already spent on the current monitor-enter
 * (sequentialYields: 0 for the first yield of a spin phase) is a direct measure of how long the lock stays taken: short waits
 * (light load) never leave the sched_yield stage, long waits (the lock owner is not running) back off exponentially. */
static uintptr_t
yieldAdaptBackoff(omrthread_library_t lib, uintptr_t sequentialYields)
{
	uintptr_t *p = lib->yieldAdaptP;
	uintptr_t tmax = (0 != p[0]) ? p[0] : 500;
	uintptr_t free_ = (0 != p[1]) ? p[1] : 3;
	uintptr_t base = (0 != p[12]) ? p[12] : 50;
	uintptr_t perDouble = (0 != p[14]) ? p[14] : 1;
	uintptr_t consumed = sequentialYields;
	uintptr_t shift = 0;
	uintptr_t t = 0;

	if (consumed < free_) {
		return 0;
	}
	shift = (consumed - free_) / perDouble;
	if (shift > 10) {
		shift = 10;
	}
	t = base << shift;
	return (t > tmax) ? tmax : t;
}

void
omrthread_yield_adapt(omrthread_library_t lib, uintptr_t sequentialYields)
{
	uintptr_t t = lib->yieldUsleepMultiplier;

#if defined(LINUX)
	if ((0 != lib->yieldAdaptMode) || (0 != lib->yieldAdaptDebug)) {
		yieldAdaptSample(lib, yieldAdaptNowNs(CLOCK_MONOTONIC_COARSE));
		if (6 == lib->yieldAdaptMode) {
			t = yieldAdaptBackoff(lib, sequentialYields);
		} else if (0 != lib->yieldAdaptMode) {
			t = lib->yieldAdaptSleepTime;
		}
	}
	if ((0 != t) && (0 != lib->yieldAdaptP[9])) {
		/* P9 = timer slack in us of the sleeping threads (kernel default 50 us: usleep(50) really takes ~104 us) */
		static __thread int slackSet = 0;
		if (0 == slackSet) {
			prctl(PR_SET_TIMERSLACK, (unsigned long)lib->yieldAdaptP[9] * 1000UL, 0, 0, 0);
			slackSet = 1;
		}
	}
	if (0 != lib->yieldAdaptDebug) {
		uint64_t start = yieldAdaptNowNs(CLOCK_MONOTONIC);
		uint64_t elapsed = 0;
		__atomic_fetch_add(&lib->yieldStat[YSTAT_YIELDS], 1, __ATOMIC_RELAXED);
		if (0 != t) {
			usleep((useconds_t)t);
			elapsed = yieldAdaptNowNs(CLOCK_MONOTONIC) - start;
			__atomic_fetch_add(&lib->yieldStat[YSTAT_SLEEPS], 1, __ATOMIC_RELAXED);
			__atomic_fetch_add(&lib->yieldStat[YSTAT_SUM_T], t, __ATOMIC_RELAXED);
			__atomic_fetch_add(&lib->yieldStat[YSTAT_SUM_SLEPT_NS], elapsed, __ATOMIC_RELAXED);
		} else {
			sched_yield();
			elapsed = yieldAdaptNowNs(CLOCK_MONOTONIC) - start;
			__atomic_fetch_add(&lib->yieldStat[YSTAT_SCHED], 1, __ATOMIC_RELAXED);
			__atomic_fetch_add(&lib->yieldStat[YSTAT_SUM_SCHED_NS], elapsed, __ATOMIC_RELAXED);
			if (elapsed < 2000) {
				__atomic_fetch_add(&lib->yieldStat[YSTAT_SCHED_FAST], 1, __ATOMIC_RELAXED);
			}
		}
		return;
	}
#endif /* defined(LINUX) */
	if (0 != t) {
		usleep((useconds_t)t);
	} else {
		sched_yield();
	}
}
#endif /* defined(OMR_THR_YIELD_ALG) */

}
