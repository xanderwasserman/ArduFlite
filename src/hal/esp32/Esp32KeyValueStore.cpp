/**
 * Esp32KeyValueStore.cpp
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 02 August 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#include "src/hal/esp32/Esp32KeyValueStore.h"

#include <cstdint>
#include <string>
#include <vector>

#include <Preferences.h>
#include <nvs.h>

namespace arduflite::hal::esp32 {

namespace {

/// One typed entry's value, as the bytes a blob of the same value holds:
/// little-endian integers of their own width, strings with their terminator.
bool typedValueBytes(nvs_handle_t handle, const char* key, nvs_type_t type,
                     std::vector<std::uint8_t>& out)
{
    const auto copy = [&out](const auto& value) {
        const auto* bytes = reinterpret_cast<const std::uint8_t*>(&value);
        out.assign(bytes, bytes + sizeof(value));
        return true;
    };

    switch (type)
    {
        case NVS_TYPE_U8:  { std::uint8_t  v{}; return nvs_get_u8 (handle, key, &v) == ESP_OK && copy(v); }
        case NVS_TYPE_I8:  { std::int8_t   v{}; return nvs_get_i8 (handle, key, &v) == ESP_OK && copy(v); }
        case NVS_TYPE_U16: { std::uint16_t v{}; return nvs_get_u16(handle, key, &v) == ESP_OK && copy(v); }
        case NVS_TYPE_I16: { std::int16_t  v{}; return nvs_get_i16(handle, key, &v) == ESP_OK && copy(v); }
        case NVS_TYPE_U32: { std::uint32_t v{}; return nvs_get_u32(handle, key, &v) == ESP_OK && copy(v); }
        case NVS_TYPE_I32: { std::int32_t  v{}; return nvs_get_i32(handle, key, &v) == ESP_OK && copy(v); }
        case NVS_TYPE_U64: { std::uint64_t v{}; return nvs_get_u64(handle, key, &v) == ESP_OK && copy(v); }
        case NVS_TYPE_I64: { std::int64_t  v{}; return nvs_get_i64(handle, key, &v) == ESP_OK && copy(v); }
        case NVS_TYPE_STR:
        {
            std::size_t length = 0;
            if (nvs_get_str(handle, key, nullptr, &length) != ESP_OK || length == 0) { return false; }
            out.resize(length);
            return nvs_get_str(handle, key, reinterpret_cast<char*>(out.data()), &length) == ESP_OK;
        }
        default:
            return false;
    }
}

} // namespace

Status Esp32KeyValueStore::begin()
{
    // Open and close once, so a namespace that cannot be created fails here
    // rather than on the first write during config load.
    Preferences preferences;
    if (!preferences.begin(_namespace, /*readOnly=*/false)) { return Status::IoError; }
    preferences.end();
    return convertTypedEntries();
}

Status Esp32KeyValueStore::convertTypedEntries()
{
    // Collected first: changing the namespace while iterating it is undefined.
    std::vector<std::pair<std::string, nvs_type_t>> typed;
    nvs_iterator_t it = nullptr;
    for (esp_err_t err = nvs_entry_find(NVS_DEFAULT_PART_NAME, _namespace, NVS_TYPE_ANY, &it);
         err == ESP_OK; err = nvs_entry_next(&it))
    {
        nvs_entry_info_t info{};
        if (nvs_entry_info(it, &info) == ESP_OK && info.type != NVS_TYPE_BLOB)
        {
            typed.emplace_back(info.key, info.type);
        }
    }
    nvs_release_iterator(it);
    if (typed.empty()) { return Status::Ok; }

    nvs_handle_t handle = 0;
    if (nvs_open(_namespace, NVS_READWRITE, &handle) != ESP_OK) { return Status::IoError; }

    // Erased before the blob is written: an entry is found by key whatever its
    // type, so erasing afterwards could remove the blob instead.
    Status result = Status::Ok;
    std::vector<std::uint8_t> bytes;
    for (const auto& [key, type] : typed)
    {
        if (!typedValueBytes(handle, key.c_str(), type, bytes) ||
            nvs_erase_key(handle, key.c_str()) != ESP_OK ||
            nvs_set_blob(handle, key.c_str(), bytes.data(), bytes.size()) != ESP_OK)
        {
            result = Status::Corrupt;
        }
    }
    if (nvs_commit(handle) != ESP_OK) { result = Status::Corrupt; }
    nvs_close(handle);
    return result;
}

Status Esp32KeyValueStore::read(const char* key, void* dst, std::size_t capacity,
                                std::size_t& outLen)
{
    outLen = 0;
    if (key == nullptr || dst == nullptr) { return Status::InvalidArg; }

    Preferences preferences;
    if (!preferences.begin(_namespace, /*readOnly=*/true)) { return Status::NotPresent; }

    const std::size_t stored = preferences.getBytesLength(key);
    if (stored == 0)
    {
        preferences.end();
        return Status::NotPresent;
    }

    if (stored > capacity)
    {
        // Refuse rather than truncate. A short read of a serialised value is
        // not a smaller value, it is a different one.
        preferences.end();
        outLen = stored;
        return Status::NoSpace;
    }

    outLen = preferences.getBytes(key, dst, stored);
    preferences.end();
    return (outLen == stored) ? Status::Ok : Status::IoError;
}

Status Esp32KeyValueStore::write(const char* key, const void* src, std::size_t len)
{
    if (key == nullptr || src == nullptr || len == 0) { return Status::InvalidArg; }

    Preferences preferences;
    if (!preferences.begin(_namespace, /*readOnly=*/false)) { return Status::IoError; }

    const std::size_t written = preferences.putBytes(key, src, len);
    preferences.end();
    return (written == len) ? Status::Ok : Status::IoError;
}

Status Esp32KeyValueStore::erase(const char* key)
{
    Preferences preferences;
    if (!preferences.begin(_namespace, /*readOnly=*/false)) { return Status::IoError; }

    const bool removed = preferences.remove(key);
    preferences.end();
    return removed ? Status::Ok : Status::NotPresent;
}

Status Esp32KeyValueStore::eraseAll()
{
    Preferences preferences;
    if (!preferences.begin(_namespace, /*readOnly=*/false)) { return Status::IoError; }

    const bool cleared = preferences.clear();
    preferences.end();
    return cleared ? Status::Ok : Status::IoError;
}

Status Esp32KeyValueStore::commit()
{
    // NVS commits on close, and every operation above closes. Nothing to do —
    // but the method exists because a platform with a write-back cache would
    // need it, and a caller must not have to know which kind it has.
    return Status::Ok;
}

} // namespace arduflite::hal::esp32
