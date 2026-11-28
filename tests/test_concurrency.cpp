#include "core/RingBuffer.hpp"
#include <catch2/catch_test_macros.hpp>
#include <atomic>
#include <thread>

TEST_CASE("TripleBuffer returns the latest published value", "[concurrency]") {
    Core::TripleBuffer<int> buf;
    CHECK(buf.consume() == 0);
    buf.publish(1);
    buf.publish(2);
    CHECK(buf.consume() == 2);
    CHECK(buf.consume() == 2); // stays valid with no new publish
    buf.publish(3);
    CHECK(buf.consume() == 3);
}

TEST_CASE("TripleBuffer never yields torn or out-of-order data across threads", "[concurrency]") {
    struct Payload { long long a; long long b; };
    Core::TripleBuffer<Payload> buf;
    std::atomic<bool> done{false};
    constexpr long long N = 200000;

    std::thread producer([&] {
        for (long long i = 1; i <= N; ++i) buf.publish({i, -i});
        done.store(true);
    });

    long long last = 0;
    bool ok = true;
    while (!done.load() || last < N) {
        const Payload p = buf.consume();
        if (p.a != -p.b || p.a < last) { ok = false; break; }
        last = p.a;
    }
    producer.join();
    CHECK(ok);
    CHECK(last == N);
}
