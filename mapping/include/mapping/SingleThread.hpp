/// @file
/// @ingroup bundle_adjustment
#pragma once

#ifndef MAPPING_SINGLETHREAD_HPP_
#define MAPPING_SINGLETHREAD_HPP_

#include <tbb/task_arena.h>

#include <omp.h>

namespace mapping
{
    /// @brief Call fn, optionally with all parallel work of TBB and OpenMP on the calling thread.
    /// @details Parallel floating point sums depend on the number of threads and on the order in which they finish,
    /// so repeatable runs need one thread.
    ///
    /// Open3D sets the OpenMP thread count with a `num_threads` clause, which overrides `omp_set_num_threads`.
    /// Therefore the parallel regions are deactivated instead (zero active levels).
    template <typename F> auto runOnOneThread(bool enabled, F &&fn)
    {
        if (!enabled)
            return fn();

        struct OpenMpSerialScope
        {
            const int levels{omp_get_max_active_levels()};
            OpenMpSerialScope() { omp_set_max_active_levels(0); }
            ~OpenMpSerialScope() { omp_set_max_active_levels(levels); }
        } const openMpSerialScope;

        tbb::task_arena arena(1);
        return arena.execute([&] { return fn(); });
    }
} // namespace mapping

#endif // MAPPING_SINGLETHREAD_HPP_
