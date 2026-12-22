#pragma once
using SemaphoreHandle_t = void*;
inline SemaphoreHandle_t xSemaphoreCreateRecursiveMutex() { return nullptr; }
inline void xSemaphoreTakeRecursive(SemaphoreHandle_t, uint32_t) {}
inline void xSemaphoreGiveRecursive(SemaphoreHandle_t) {}
