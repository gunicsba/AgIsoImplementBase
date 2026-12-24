//================================================================================================
/// @file agopengps.hpp
///
/// @brief OPTIONAL: speed and sections from AgOpenGPS over the network, without ISOBUS.
/// @details Nothing in the base uses this file. A machine that does not include it has no AgOpenGPS, and it can be
/// deleted, together with Implement::external_sections() and SectionSource::External, when nobody needs it any more.
/// The better way is a Task Controller: AgOpenGPS has one, and then the sections and the rate come over ISOBUS.
///
/// Your network code gives every UDP packet to on_packet(). In the machine:
/// @code
/// std::optional<agiso::Speed> choose_speed(const agiso::SpeedSources &bus) override
/// {
///     const auto speed = agOpenGps.get_speed(now_ms());
///     return speed ? speed : Implement::choose_speed(bus);
/// }
/// std::optional<std::vector<bool>> external_sections() override { return agOpenGps.get_sections(SECTIONS, now_ms()); }
/// @endcode
//================================================================================================
#ifndef AGISO_IMPLEMENT_AGOPENGPS_HPP
#define AGISO_IMPLEMENT_AGOPENGPS_HPP

#include "agiso_implement/implement.hpp"

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

namespace agiso
{
	class AgOpenGps
	{
	public:
		static constexpr std::size_t MAX_SECTIONS = 16; ///< In the packets that this class reads
		static constexpr std::uint32_t TIMEOUT_MS = 1500; ///< The packets come with every GPS position

		/// @brief A setting of the operator. It is off until you switch it on, and then forgets everything it knew.
		void set_enabled(bool on)
		{
			const std::lock_guard<std::mutex> lock(mutex);
			enabled = on;
			speed = {};
			sections = {};
		}
		bool get_enabled() const
		{
			const std::lock_guard<std::mutex> lock(mutex);
			return enabled;
		}

		/// @brief Takes a UDP packet. Can be called from any thread.
		/// @returns true if it was one with the speed or the sections
		bool on_packet(const std::uint8_t *data, std::size_t size, std::uint32_t now_ms)
		{
			// 80 81, sender, number, length of the data, 8 bytes of data, sum of all from the sender on
			if ((nullptr == data) || (PACKET_SIZE != size) || (0x80 != data[0]) || (0x81 != data[1]) || (FROM_AGOPENGPS != data[2]) || (PACKET_SIZE - 6 != data[4]))
			{
				return false;
			}
			std::uint8_t sum = 0;
			for (std::size_t i = 2; i < PACKET_SIZE - 1; i++)
			{
				sum = static_cast<std::uint8_t>(sum + data[i]);
			}
			if (sum != data[PACKET_SIZE - 1])
			{
				return false;
			}
			const std::lock_guard<std::mutex> lock(mutex);
			if (STEER_DATA == data[3])
			{
				speed = { static_cast<std::uint16_t>(data[5] | (data[6] << 8)), now_ms, true };
				return true;
			}
			if (MACHINE_DATA == data[3])
			{
				sections = { static_cast<std::uint16_t>(data[11] | (data[12] << 8)), now_ms, true };
				return true;
			}
			return false;
		}

		/// @returns Empty when it is switched off or AgOpenGPS went silent. It does not send the direction
		std::optional<Speed> get_speed(std::uint32_t now_ms) const
		{
			const std::lock_guard<std::mutex> lock(mutex);
			if (!fresh(speed, now_ms))
			{
				return std::nullopt;
			}
			Speed result;
			result.source = SpeedSource::Own;
			result.kmh = static_cast<float>(speed.value) * 0.1f;
			return result;
		}

		/// @param[in] count The number of Geometry::sections, at most MAX_SECTIONS
		/// @returns Empty when it is switched off, AgOpenGPS went silent, or there are too many sections
		std::optional<std::vector<bool>> get_sections(std::size_t count, std::uint32_t now_ms) const
		{
			const std::lock_guard<std::mutex> lock(mutex);
			if (!fresh(sections, now_ms) || (count > MAX_SECTIONS))
			{
				return std::nullopt;
			}
			std::vector<bool> result(count);
			for (std::size_t i = 0; i < count; i++)
			{
				result[i] = 0 != (sections.value & (1U << i));
			}
			return result;
		}

	private:
		static constexpr std::size_t PACKET_SIZE = 14;
		static constexpr std::uint8_t FROM_AGOPENGPS = 0x7F;
		static constexpr std::uint8_t STEER_DATA = 254;
		static constexpr std::uint8_t MACHINE_DATA = 239;

		struct Value
		{
			std::uint16_t value = 0;
			std::uint32_t time_ms = 0;
			bool received = false;
		};
		bool fresh(const Value &value, std::uint32_t now_ms) const
		{
			// signed: the packet can be newer than now_ms, it comes from another thread
			return enabled && value.received && (static_cast<std::int32_t>(now_ms - value.time_ms) <= static_cast<std::int32_t>(TIMEOUT_MS));
		}

		mutable std::mutex mutex;
		Value speed, sections;
		bool enabled = false;
	};
}

#endif // AGISO_IMPLEMENT_AGOPENGPS_HPP
