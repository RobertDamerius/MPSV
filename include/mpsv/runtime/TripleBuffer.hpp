#pragma once


#include <mpsv/common/Common.hpp>


namespace mpsv::runtime {


/**
 * @brief Wait-free triple buffer for a single producer and a single consumer.
 * Three slots: one owned by the producer, one by the consumer, one in between. Publish() and Fetch() swap ownership
 * with a single atomic exchange, so no slot is ever accessed by both threads: no payload atomics, no retries, no copies.
 */
template <typename Tdata> class TripleBuffer {
        static_assert(std::atomic<std::uint32_t>::is_always_lock_free, "32-bit atomics must be lock-free");
        static_assert(sizeof(std::size_t) == 8U, "64-bit target required");

    public:
        /* Make this class non-copyable */
        TripleBuffer() = default;
        TripleBuffer(const TripleBuffer&) = delete;
        TripleBuffer& operator=(const TripleBuffer&) = delete;

        /* PRODUCER */

        /**
         * @brief Returns a reference to the slot that can be written to.
         * @return Reference to the write buffer slot.
         */
        [[nodiscard]] Tdata& Back() noexcept {
            return m_slots[m_back];
        }

        /**
         * @brief Publishes the filled slot.
         * @details Do not use the old GetWriteBuffer() reference afterwards.
         */
        void Publish() noexcept {
            m_back = m_shared.exchange(m_back | kFresh, std::memory_order_acq_rel) & kIndexMask;
        }

        /* CONSUMER */

        /**
         * @brief Takes over the newest published slot.
         * @return True if a new slot was taken over, false otherwise.
         */
        bool Fetch() noexcept {
            if ((m_shared.load(std::memory_order_relaxed) & kFresh) == 0) {
                return false;
            }
            m_front = m_shared.exchange(m_front, std::memory_order_acq_rel) & kIndexMask;
            return true;
        }

        /**
         * @brief Returns a reference to the slot that can be read from.
         * @return Reference to the read buffer slot.
         */
        [[nodiscard]] const Tdata& Front() const noexcept {
            return m_slots[m_front];
        }

    private:
        static constexpr std::uint32_t kIndexMask{0x3U};
        static constexpr std::uint32_t kFresh{0x4U};
        static constexpr std::size_t kCacheLine{64U};

        std::array<Tdata, 3> m_slots{};                                // Three slots, one for each state: producer, consumer, in-between.
        alignas(kCacheLine) std::atomic<std::uint32_t> m_shared{1U};   // Shared state: 2 bits for index, 1 bit for freshness.
        alignas(kCacheLine) std::uint32_t m_back{0U};                  // Index of the slot currently owned by the producer.
        alignas(kCacheLine) std::uint32_t m_front{2U};                 // Index of the slot currently owned by the consumer.
};


} /* namespace: mpsv::runtime */
