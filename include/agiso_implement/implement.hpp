//================================================================================================
/// @file implement.hpp
///
/// @brief The interface a machine implements to become an ISOBUS implement.
/// @details Everything marked MANDATORY is pure virtual or checked by ImplementRuntime::start(), so
/// a machine that forgets it does not compile or does not start. Everything marked OPTIONAL has a
/// default that does nothing.
///
/// All functions are called from the thread that calls ImplementRuntime::update(), never from the
/// CAN threads. A machine needs no locks, but must not block in any of them.
//================================================================================================
#ifndef AGISO_IMPLEMENT_IMPLEMENT_HPP
#define AGISO_IMPLEMENT_IMPLEMENT_HPP

#include "isobus/isobus/can_NAME.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool.hpp"
#include "isobus/isobus/isobus_diagnostic_protocol.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace agiso
{
	class ImplementRuntime;

	/// @brief The result of an ISOBUS conformance test, sent in the compliance certification message
	struct Certification
	{
		std::uint16_t year = 0; ///< Year of the test protocol
		std::uint8_t revision = 0; ///< Revision of the test protocol
		isobus::DiagnosticProtocol::CertificationLaboratoryType laboratoryType = isobus::DiagnosticProtocol::CertificationLaboratoryType::NotAvailable; ///< Who approved the laboratory
		std::uint16_t laboratoryId = 0; ///< Manufacturer code of the laboratory
		std::uint16_t referenceNumber = 0; ///< Assigned by the laboratory
	};

	/// @brief Who this ECU is: its NAME (ISO 11783-5) and its identification messages (ISO 11783-12, Annex B)
	/// @details There are no defaults on purpose. A copied default is how two machines end up with the same NAME.
	struct Identity
	{
		// --- NAME, MANDATORY ---
		std::optional<std::uint16_t> manufacturerCode; ///< Your own code. 1407 is the one of the AgIsoStack++ examples: for the bench, not for sale
		std::optional<std::uint32_t> identityNumber; ///< 21 bits, different on every unit ever built, e.g. from the serial number or the MAC address
		std::optional<std::uint8_t> deviceClass; ///< ISO 11783-1: 2 tillage, 4 planters and seeders, 6 sprayers...
		std::optional<std::uint8_t> functionCode; ///< See isobus::NAME::Function
		// --- NAME, only for a machine with several equal ECUs ---
		std::uint8_t deviceClassInstance = 0;
		std::uint8_t functionInstance = 0;
		std::uint8_t ecuInstance = 0;
		/// The address saved by on_address_claimed(), so that the ECU gets the same one after a restart
		std::optional<std::uint8_t> preferredAddress;

		// --- ECU identification, MANDATORY. No '*' in any of the texts, it is the separator on the bus ---
		std::string partNumber;
		std::string serialNumber;
		std::string manufacturerName;
		std::string hardwareId; ///< Connects this hardware to its conformance test report
		std::string location; ///< OPTIONAL, where the ECU is on the machine
		std::string type; ///< OPTIONAL

		// --- Software and product identification, MANDATORY ---
		std::string softwareVersion;
		std::string productCode;
		std::string productBrand;
		std::string productModel;

		/// Leave it empty until the machine is certified. "Not available" is sent then.
		std::optional<Certification> certification;
	};

	/// @brief How the machine is connected to the tractor, the values of DDI 157
	enum class Connector : std::uint8_t
	{
		Unknown = 0,
		Drawbar = 1,
		ThreePointSemiMounted = 2,
		ThreePointMounted = 3,
		BallType = 8,
		SelfPropelled = 9
	};

	struct Section
	{
		std::int32_t width_mm = 0;
		std::int32_t offsetX_mm = 0; ///< From the line of the boom, forward is positive
	};

	/// @brief The shape of the machine and what can be switched on it.
	/// @details The device description for the TC, the section control and the area counter are all made from this.
	/// X points forward and Y to the right, in mm, from the device reference point: the axle of a trailed
	/// machine, the hitch point of a mounted one.
	struct Geometry
	{
		Connector connector = Connector::Unknown;
		std::int32_t connectorX_mm = 0; ///< Trailed: the length of the drawbar. Mounted: 0
		std::int32_t boomX_mm = 0; ///< The line where the machine works. Negative when it is behind the reference point
		std::int32_t boomY_mm = 0; ///< The middle of the boom, for a machine that works offset to one side
		std::vector<Section> sections; ///< From left to right. A machine without sections has one, of its full width
		bool sectionControl = false; ///< The sections can be switched one by one, also by the TC (TC-SC)
		std::uint16_t turnOnTime_ms = 0; ///< From the command until the material reaches the ground
		std::uint16_t turnOffTime_ms = 0;
		bool workSwitch = false; ///< There is a sensor for the working position, needs read_work_switch()

		std::int32_t width_mm() const
		{
			std::int32_t sum = 0;
			for (const Section &section : sections)
			{
				sum += section.width_mm;
			}
			return sum;
		}
	};

	/// @brief The part of the device description that the base makes, to connect your own objects to it
	namespace ddop
	{
		constexpr std::uint16_t DEVICE_OBJECT = 100, CONNECTOR_OBJECT = 101, BOOM_OBJECT = 102; ///< Object ids
		constexpr std::uint16_t DEVICE_ELEMENT = 0, CONNECTOR_ELEMENT = 1, BOOM_ELEMENT = 2, FIRST_SECTION_ELEMENT = 3; ///< Element numbers
		constexpr std::uint16_t FIRST_OWN_OBJECT = 2000; ///< Yours start here
		constexpr std::uint16_t FIRST_OWN_ELEMENT = 1000; ///< Yours start here, up to 4095

		/// @brief Makes an object the child of a device element
		/// @returns false if there is no such element
		bool add_child(isobus::DeviceDescriptorObjectPool &pool, std::uint16_t parentObject, std::uint16_t childObject);
	}

	/// @brief What the machine uses. The functionalities message (ISO 11783-12, B.9) is made from this, so
	/// they can't differ. Do not switch on what is not finished.
	struct Capabilities
	{
		bool virtualTerminal = false; ///< Needs object_pool()
		bool taskController = false; ///< Needs geometry(). Section control comes from Geometry::sectionControl
		std::uint8_t rateChannels = 0; ///< Rates the TC can set from a prescription map (TC-GEO). 0: none
		/// Without a speed message from the tractor the machine goes to the safe state. Leave it off only if
		/// the machine is safe without the tractor (ISO 11783-9, 4.7).
		bool safeStateWithoutTractorSpeed = true;
	};

	/// @brief Why the machine has to be in the safe state
	enum class SafeReason : std::uint8_t
	{
		Startup, ///< Called once from start(), so that the outputs begin in a known state
		AddressLost, ///< The ECU has no address, so it can't communicate
		VtLost, ///< No VT Status message for 3 s (ISO 11783-6, 4.6.9)
		TractorLost, ///< No speed message for 1.5 s, see Capabilities::safeStateWithoutTractorSpeed
		StopAll, ///< The operator pressed "Stop all implement operations" (PGN 0xFD02)
		Shutdown ///< ImplementRuntime::stop()
	};

	/// @brief The state of the bus, passed to every tick()
	struct Inputs
	{
		float elapsed_s = 0; ///< Since the previous tick()
		/// The only permission to move anything. It is off after start(), goes off with every SafeReason, and
		/// comes back only by ImplementRuntime::request_operation().
		bool operating = false;
		/// One for each Geometry::sections, true: this section has to work now. Already decided from operating, the work
		/// switch, the operator's selection and the TC, so just copy it to the outputs.
		std::vector<bool> sections;
		bool inWorkPosition = false; ///< Always true without Geometry::workSwitch
		bool sectionsAutomatic = false; ///< The TC switches the sections
		std::optional<float> speed_kmh; ///< Empty: no tractor sends one
		bool vtConnected = false;
		bool tcConnected = false; ///< When it goes off: back to the operator's own rate
		bool tcTaskActive = false;
	};

	/// @brief An object pool made with AgIsoTerminalDesigner or a generator. The data must live as long as the runtime.
	struct ObjectPool
	{
		const std::uint8_t *data = nullptr;
		std::uint32_t size = 0;
		std::string version; ///< Up to 7 characters. MUST change with the pool, or a VT shows the old one it stored
		std::uint32_t dataMaskSize = 480; ///< The size the pool was drawn for, the stack scales it to the VT
		std::uint32_t softKeyHeight = 60;
	};

	/// @brief Something the operator did on the Virtual Terminal
	struct VtEvent
	{
		enum class Type
		{
			SoftKey, ///< key and action are set
			Button, ///< key and action are set
			Number ///< value is set. Also input lists and check boxes
		};
		using Action = isobus::VirtualTerminalClient::KeyActivationCode;

		Type type = Type::SoftKey;
		std::uint16_t objectId = 0;
		std::uint8_t key = 0; ///< The key code from the pool
		Action action = Action::ButtonUnlatchedOrReleased;
		std::uint32_t value = 0; ///< As in the pool, before its offset and scale
	};

	/// @brief The machine
	class Implement
	{
	public:
		virtual ~Implement() = default;

		// === MANDATORY ===========================================================================

		virtual Identity identity() const = 0;

		virtual Capabilities capabilities() const = 0;

		/// @brief Bring every output to the state that can't hurt anyone: valves closed, motors off.
		/// @details Runs before anything else in the same update(). It has to work in every state of the
		/// machine, also twice in a row, and it must not wait for anything.
		virtual void enter_safe_state(SafeReason reason) = 0;

		/// @brief The control loop: read the inputs, calculate, write the outputs.
		/// @details Called in every ImplementRuntime::update(). Drive outputs only while in.operating is true.
		virtual void tick(const Inputs &in) = 0;

		// === OPTIONAL ============================================================================

		/// @brief Called at the end of ImplementRuntime::start(). Keep the reference to reach the VT, TC and faults.
		virtual void on_start(ImplementRuntime &runtime) { static_cast<void>(runtime); }

		/// @brief The ECU got an address. Save it and return it as Identity::preferredAddress after a restart.
		virtual void on_address_claimed(std::uint8_t address) { static_cast<void>(address); }

		// --- The machine, MANDATORY with Capabilities::taskController, useful without it too ---

		/// @details When the operator changes it in a menu, call ImplementRuntime::geometry_changed().
		virtual Geometry geometry() const { return {}; }

		/// @brief Is the machine in the working position? Called before every tick() with Geometry::workSwitch.
		/// @returns false also when the sensor is faulty
		virtual bool read_work_switch() { return false; }

		// --- Virtual Terminal, MANDATORY with Capabilities::virtualTerminal ---

		/// @details The home screen has to show that the machine obeys "Stop all implement operations".
		virtual ObjectPool object_pool() const { return {}; }

		/// @brief The VT has just loaded the pool. It shows the values of the pool, so send all of yours again.
		virtual void on_vt_connected() {}

		/// @brief A key, button or input. Start the machine from here only, with ImplementRuntime::request_operation().
		virtual void on_vt_event(const VtEvent &event) { static_cast<void>(event); }

		// --- Task Controller. The base does the geometry, sections, work state and area, this is for the rest ---

		/// @brief Add your own objects to the device description: tanks, rates, pressures...
		/// @details Use ids from ddop::FIRST_OWN_OBJECT and ddop::FIRST_OWN_ELEMENT, and ddop::add_child().
		/// @returns false if an object could not be added, start() fails then
		virtual bool extend_ddop(isobus::DeviceDescriptorObjectPool &pool) const
		{
			static_cast<void>(pool);
			return true;
		}

		/// @brief The TC asks for a value of yours.
		/// @returns false if the element has no such value
		virtual bool tc_read(std::uint16_t element, std::uint16_t ddi, std::int32_t &value)
		{
			static_cast<void>(element);
			static_cast<void>(ddi);
			static_cast<void>(value);
			return false;
		}

		/// @brief The TC sets a value of yours, e.g. a rate. It must never start the machine.
		/// @returns false if the value can't be set
		virtual bool tc_write(std::uint16_t element, std::uint16_t ddi, std::int32_t value)
		{
			static_cast<void>(element);
			static_cast<void>(ddi);
			static_cast<void>(value);
			return false;
		}
	};
}

#endif // AGISO_IMPLEMENT_IMPLEMENT_HPP
