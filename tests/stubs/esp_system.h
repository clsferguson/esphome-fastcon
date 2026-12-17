#pragma once

// Native test stub: heap probe used by the Fastcon reclaim diagnostics.
inline size_t esp_get_free_heap_size()
{
    return 200000;
}