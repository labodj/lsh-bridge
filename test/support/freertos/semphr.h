#pragma once

#include <mutex>

using StaticSemaphore_t = std::mutex;
using SemaphoreHandle_t = StaticSemaphore_t *;
inline constexpr int portMAX_DELAY = -1;

inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *storage)
{
    return storage;
}
inline void xSemaphoreTake(SemaphoreHandle_t semaphore, int)
{
    semaphore->lock();
}
inline void xSemaphoreGive(SemaphoreHandle_t semaphore)
{
    semaphore->unlock();
}
