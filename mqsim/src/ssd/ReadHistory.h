#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

namespace readtoll {
namespace history {
using Key = std::pair<unsigned, std::uint64_t>; // stream and logical page

// Separate arrays avoid padding a 4-byte page ID and a 2-byte link to 8 bytes.
// For a common stream, one table header holds the stream ID. Mixed streams,
// wide LPAs and very large windows use full keys rather than truncating them.
class ReadTable {
    using Index = std::uint16_t;
    enum : Index { Hot = 0x8000, End = 0x7fff };
    // The high 13 bits of the 32-bit hash select one of 8,192 buckets.
    enum : unsigned { BucketBits = 13, Buckets = 1u << BucketBits };

    struct Hash {
        std::size_t operator()(const Key& key) const {
            const auto h = std::hash<std::uint64_t>()(key.second);
            return h ^ (std::hash<unsigned>()(key.first) + 0x9e3779b9u + (h << 6) + (h >> 2));
        }
    };
    using FullTable = std::unordered_map<Key, bool, Hash>;
    std::unique_ptr<FullTable> full;
    unsigned stream = 0;
    std::vector<Index> heads, links;
    std::vector<std::uint32_t> pages;
    Index free_head = End;
    std::size_t count = 0;

    static unsigned bucket(std::uint32_t page) {
        return static_cast<std::uint32_t>(page * 2654435761u) >> (32 - BucketBits);
    }
    bool fits(const Key& key) const {
        return key.first == stream && key.second <= std::numeric_limits<std::uint32_t>::max();
    }
    Index find(const Key& key) const {
        if (!count || !fits(key)) return End;
        Index i = heads[bucket(static_cast<std::uint32_t>(key.second))];
        while (i != End && pages[i] != key.second) i = links[i] & End;
        return i;
    }
    void widen() {
        std::unique_ptr<FullTable> next(new FullTable);
        next->reserve(count + 1);
        for (auto head : heads)
            for (Index i = head; i != End; i = links[i] & End)
                next->emplace(Key(stream, pages[i]), bool(links[i] & Hot));
        full = std::move(next);
        std::vector<Index>().swap(heads);
        std::vector<Index>().swap(links);
        std::vector<std::uint32_t>().swap(pages);
        count = 0;
        free_head = End;
    }
public:
    std::size_t size() const { return full ? full->size() : count; }
    bool wide() const { return bool(full); }
    std::size_t compact_bytes() const {
        return (heads.capacity() + links.capacity()) * sizeof(Index)
             + pages.capacity() * sizeof(std::uint32_t);
    }
    void clear() {
        full.reset();
        std::fill(heads.begin(), heads.end(), End);
        pages.clear();
        links.clear();
        count = 0;
        free_head = End;
    }
    bool contains(const Key& key) const {
        return full ? full->count(key) != 0 : find(key) != End;
    }
    bool hot(const Key& key) const {
        if (full) {
            const auto it = full->find(key);
            return it != full->end() && it->second;
        }
        const auto i = find(key);
        return i != End && (links[i] & Hot);
    }
    void insert(const Key& key) {
        if (!full && !count) stream = key.first;
        if (!full && (!fits(key) || count == End)) widen();
        if (full) {
            full->emplace(key, false);
            return;
        }
        if (find(key) != End) return;
        if (heads.empty()) {
            heads.assign(Buckets, End);
            pages.reserve(Buckets);
            links.reserve(Buckets);
        }
        const auto page = static_cast<std::uint32_t>(key.second);
        Index& head = heads[bucket(page)];
        Index i = free_head;
        if (i == End) {
            i = static_cast<Index>(pages.size());
            pages.push_back(page);
            links.push_back(head);
        } else {
            free_head = links[i];
            pages[i] = page;
            links[i] = head;
        }
        head = i;
        ++count;
    }
    void erase(const Key& key) {
        if (full) { full->erase(key); return; }
        if (!count || !fits(key)) return;
        Index* link = &heads[bucket(static_cast<std::uint32_t>(key.second))];
        while ((*link & End) != End) {
            const Index i = *link & End;
            if (pages[i] == key.second) {
                *link = (*link & Hot) | (links[i] & End);
                links[i] = free_head;
                free_head = i;
                --count;
                return;
            }
            link = &links[i];
        }
    }
    // Store the intersection flag in the newest table. It remains queryable
    // after the oldest table is recycled, even on the first read of a window.
    void mark(const ReadTable& previous, const ReadTable& oldest, std::vector<Key>& hits) {
        if (full) {
            for (auto& entry : *full) {
                entry.second = previous.contains(entry.first) && oldest.contains(entry.first);
                if (entry.second) hits.push_back(entry.first);
            }
            return;
        }
        for (auto head : heads) {
            for (Index i = head; i != End; i = links[i] & End) {
                const Key key(stream, pages[i]);
                if (previous.contains(key) && oldest.contains(key)) {
                    links[i] |= Hot;
                    hits.push_back(key);
                }
            }
        }
    }
};

class ReadHistory {
    std::array<ReadTable, 3> tables;
    unsigned current = 0;
    unsigned previous() const { return (current + 2) % 3; }
public:
    void clear() {
        for (auto& t : tables) t.clear();
        current = 0;
    }
    void insert(const Key& key) { tables[current].insert(key); }
    void erase(const Key& key) { for (auto& t : tables) t.erase(key); }
    bool hot(const Key& key) const { return tables[previous()].hot(key); }
    std::size_t size() const { return tables[current].size(); }
    bool wide() const { return tables[current].wide(); }
    std::size_t compact_bytes() const {
        return tables[0].compact_bytes() + tables[1].compact_bytes() + tables[2].compact_bytes();
    }
    std::vector<Key> close() {
        const unsigned oldest = (current + 1) % 3;
        std::vector<Key> hits;
        if (tables[previous()].size() && tables[oldest].size())
            tables[current].mark(tables[previous()], tables[oldest], hits);
        current = oldest;
        tables[current].clear();
        // Preserve admission order (and therefore ties) across hash layouts.
        std::sort(hits.begin(), hits.end());
        return hits;
    }
};

} // namespace history
} // namespace readtoll
