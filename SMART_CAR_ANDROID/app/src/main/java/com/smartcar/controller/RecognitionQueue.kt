package com.smartcar.controller

import java.util.concurrent.locks.ReentrantLock
import kotlin.concurrent.withLock

/** Single consumer; capture never waits for decode or buffer capacity. */
internal class RecognitionQueue<T : Any>(private val finalCapacity: Int) {
    private val lock = ReentrantLock()
    private val ready = lock.newCondition()
    private val finals = ArrayDeque<T>()
    private var partial: T? = null
    private var closed = false

    fun offerFinal(job: T): Boolean = lock.withLock {
        partial = null
        if (closed || finals.size >= finalCapacity) return false
        finals.addLast(job)
        ready.signal()
        true
    }

    fun offerPartial(job: T) = lock.withLock {
        if (!closed && finals.isEmpty() && partial == null) {
            partial = job
            ready.signal()
        }
    }

    fun take(): T? = lock.withLock {
        while (!closed && finals.isEmpty() && partial == null) ready.await()
        if (closed) null else if (finals.isNotEmpty()) finals.removeFirst() else partial.also { partial = null }
    }

    fun clear() = lock.withLock { finals.clear(); partial = null }
    fun close() = lock.withLock { closed = true; finals.clear(); partial = null; ready.signalAll() }
}
