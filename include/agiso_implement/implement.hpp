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
		Drawbar = 1, ///< ISO 6489-3
		ThreePointSemiMounted = 2, ///< ISO 730
		ThreePointMounted = 3, ///< ISO 730
		HitchHook = 4, ///< ISO 6489-1
		Clevis40 = 5, ///< ISO 6489-2
		Piton = 6, ///< ISO 6489-4
		Cuna = 7, ///< ISO 6489-5
		BallType = 8, ///< ISO 24347
		SelfPropelled = 9,
		PivotWagon = 10 ///< ISO 5692-2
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
		std::optional<std::int32_t> pivotX_mm; ///< A steering drawbar: where it turns, from the reference point (DDI 264)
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

	/// @brief The types of AUX-N functions, ISO 11783-6, Table J.5
	using AuxType = isobus::VirtualTerminalClient::AuxiliaryTypeTwoFunctionType;

	/// @brief What the machine uses. The functionalities message (ISO 11783-12, B.9) is made from this, so
	/// they can't differ. Do not switch on what is not finished.
	struct Capabilities
	{
		bool virtualTerminal = false; ///< Needs object_pool()
		bool taskController = false; ///< Needs geometry(). Section control comes from Geometry::sectionControl
		std::uint8_t rateChannels = 0; ///< Rates the TC can set from a prescription map (TC-GEO). 0: none
		/// The types of the auxiliary functions (joystick) in the object pool. Empty: no AUX-N
		std::vector<AuxType> auxFunctions;
		/// The ground wheel drives the machine, there is no motor. The ECU can switch clutches and sections. Lowering the machine
		/// switches Inputs::operating on, so there is no START key. After a reason for the safe state the operator has to lift
		/// and lower it again. Needs Geometry::workSwitch.
		bool groundDrive = false;
		/// The ECU has no outputs at all, it only reports what the machine does. Inputs::sections follows the work switch, also
		/// in the safe state, and Inputs::operating is always off. With clutches or section valves use groundDrive.
		bool documentationOnly = false;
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
		Shutdown, ///< ImplementRuntime::stop()
		/// The VT found an error in a mask, so the operator may not see the STOP key (ISO 11783-6, H.14, H.16). The machine
		/// stops once, and can be started again. See Implement::on_vt_screen_error() for the objects.
		ScreenError
	};

	/// @brief Who keeps a movement on a standing machine under control, see ImplementRuntime::begin_service()
	enum class Service : std::uint8_t
	{
		/// The operator holds a key or button. Call hold_service() for every "still held" of the VT or the joystick, or in
		/// every tick() for a button on the machine. It ends 300 ms after the last one (ISO 11783-6, H.2 and J.7.9).
		WhileHeld,
		/// It runs on until end_service(), so STOP has to be within reach: it ends when the VT shows another machine.
		WhileScreenShown
	};

	enum class SpeedSource : std::uint8_t
	{
		None,
		MachineSelected, ///< The one the tractor or the operator selected
		Ground, ///< Radar
		Wheel, ///< Wheels of the tractor
		Gps, ///< NMEA 2000 speed over ground
		Own, ///< Not from the bus: a sensor of the machine, AgOpenGPS...
		Simulated ///< ImplementRuntime::simulate_speed(). Show it to the operator
	};

	enum class Direction : std::uint8_t
	{
		Unknown, ///< The source does not tell. Decide yourself if the machine may work then
		Forward,
		Reverse
	};

	struct Speed
	{
		SpeedSource source = SpeedSource::Own;
		float kmh = 0; ///< Never negative, see direction
		Direction direction = Direction::Unknown;
		/// Travelled since the previous tick(), in any direction. Empty: the base calculates it from kmh
		std::optional<double> distance_m;
	};

	/// @brief Every speed there is. Empty: nobody sends it, or the sender reports an error
	struct SpeedSources
	{
		std::optional<Speed> machineSelected, ground, wheel, gps;
		std::optional<Speed> own; ///< Implement::own_speed()

		const std::optional<Speed> &get(SpeedSource source) const
		{
			static const std::optional<Speed> NONE;
			switch (source)
			{
				case SpeedSource::MachineSelected:
					return machineSelected;
				case SpeedSource::Ground:
					return ground;
				case SpeedSource::Wheel:
					return wheel;
				case SpeedSource::Gps:
					return gps;
				case SpeedSource::Own:
					return own;
				default:
					return NONE;
			}
		}
	};

	/// @brief Who switches the sections
	enum class SectionSource : std::uint8_t
	{
		Operator, ///< Not automatic
		TaskController,
		External ///< Implement::external_sections(), e.g. AgOpenGPS over the network
	};

	/// @brief The state of the bus, passed to every tick()
	struct Inputs
	{
		float elapsed_s = 0; ///< Since the previous tick()
		/// The permission to move anything while working. It is off after start(), goes off with every SafeReason, and
		/// comes back only by ImplementRuntime::request_operation(), or by lowering with Capabilities::groundDrive.
		bool operating = false;
		/// The permission to move something on a standing machine: calibration, test run, filling...
		/// Never on together with operating. See ImplementRuntime::begin_service()
		bool service = false;
		/// One for each Geometry::sections, true: this section has to work now. Already decided from operating, the work
		/// switch, the operator's selection and the TC, so just copy it to the outputs.
		std::vector<bool> sections;
		bool inWorkPosition = false; ///< Always true without Geometry::workSwitch
		SectionSource sectionSource = SectionSource::Operator; ///< Who switches the sections now
		/// From Implement::choose_speed(). Empty: there is none
		std::optional<float> speed_kmh;
		SpeedSource speedSource = SpeedSource::None; ///< Where speed_kmh comes from
		Direction direction = Direction::Unknown;
		/// Travelled since the previous tick(), always positive. From the distance counter of the source, which the base
		/// follows over its overflow and restart. It comes in steps, because the bus sends it only every 100 ms.
		double distance_m = 0;
		SpeedSources speeds; ///< All of them, also those that are not used now
		bool vtConnected = false;
		bool screenShown = false; ///< The VT shows the data mask of this machine now, so its keys are within reach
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
		/// The machine scales the pool itself in Implement::read_object_pool(). data can stay empty then, but not size
		bool ownScaling = false;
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

	/// @brief An error that the VT found in the object pool
	struct VtScreenError
	{
		std::uint16_t maskId = 0; ///< The mask with the error
		std::uint16_t objectId = 0xFFFF; ///< The object with the error, if the VT tells it
		bool poolDeleted = false; ///< The VT threw the pool away
	};

	/// @brief A message of a joystick or button box for one of your auxiliary functions (ISO 11783-6, J.7.9)
	struct AuxEvent
	{
		std::uint16_t functionId = 0; ///< The Auxiliary Function object in your pool
		AuxType type = AuxType::BooleanMomentary;
		std::uint16_t value1 = 0; ///< The position, see Table J.5
		std::uint16_t value2 = 0;
		/// Boolean types: the operator has just activated it. The state is repeated every 200 ms or 1 s, so use this and not
		/// value1 to start or toggle something: a switch that was left on must not start the machine again after a stop.
		bool activated = false;
	};

	/// @brief The inputs of one joystick that the operator assigned to your functions
	struct AuxDevice
	{
		struct Assignment
		{
			std::uint16_t functionId = 0; ///< In your pool
			std::uint16_t inputId = 0; ///< In the pool of the joystick
			AuxType type = AuxType::BooleanMomentary;
		};
		std::uint64_t name = 0; ///< The NAME of the joystick
		std::uint16_t model = 0;
		std::vector<Assignment> assignments;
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
		/// @details Called in every ImplementRuntime::update(). Drive outputs only while in.operating or in.service is true.
		virtual void tick(const Inputs &in) = 0;

		// === OPTIONAL ============================================================================

		/// @brief Called at the end of ImplementRuntime::start(). Keep the reference to reach the VT, TC and faults.
		virtual void on_start(ImplementRuntime &runtime) { static_cast<void>(runtime); }

		/// @brief The ECU got an address. Save it and return it as Identity::preferredAddress after a restart.
		virtual void on_address_claimed(std::uint8_t address) { static_cast<void>(address); }

		/// @brief A speed that does not come from the bus: a wheel sensor on the machine, AgOpenGPS (see agopengps.hpp)...
		/// @details Called once before every tick(). It is used only if SpeedSource::Own is in speed_order().
		/// @returns Empty when there is no valid speed
		virtual std::optional<Speed> own_speed() { return std::nullopt; }

		/// @brief Your order of the speed sources. The first one that has a valid speed now is used, so the rest are the spare ones.
		/// @details It can come from a setting and change at any time. A source that is not in it is never used. The sources differ
		/// a little, so the rate can change a little when one takes over: show Inputs::speedSource to the operator. Set
		/// Capabilities::safeStateWithoutTractorSpeed to false if the tractor does not have to send a speed.
		virtual std::vector<SpeedSource> speed_order() const { return { SpeedSource::MachineSelected, SpeedSource::Ground, SpeedSource::Wheel }; }

		/// @brief The speed and distance the machine works with, the area is counted from it. The default follows speed_order().
		/// @details Override it only if an order is not enough, e.g. to compare two sources. Called once before every tick().
		/// @returns One of them, or another one with SpeedSource::Own. Empty when there is no valid speed
		virtual std::optional<Speed> choose_speed(const SpeedSources &speeds)
		{
			for (const SpeedSource source : speed_order())
			{
				const std::optional<Speed> &speed = speeds.get(source);
				if (speed.has_value())
				{
					return speed;
				}
			}
			return std::nullopt;
		}

		// --- Languages ---

		/// @brief The languages the machine has, two letters each: { "en", "hu", "de" }. As many as you like.
		/// @details The operator's language comes from the VT. The first one is used when yours has no such language.
		virtual std::vector<std::string> languages() const { return { "en" }; }

		/// @brief Translates a text of the base in the device description, such as "Boom" or "Section"
		/// @returns UTF-8, or the same text if there is no translation
		virtual std::string translate(const std::string &text, const std::string &language) const
		{
			static_cast<void>(language);
			return text;
		}

		// --- The machine, MANDATORY with Capabilities::taskController, useful without it too ---

		/// @details When the operator changes it in a menu, call ImplementRuntime::geometry_changed().
		virtual Geometry geometry() const { return {}; }

		/// @brief Is the machine in the working position? Called before every tick() with Geometry::workSwitch.
		/// @returns false also when the sensor is faulty
		virtual bool read_work_switch() { return false; }

		/// @brief The sections as something other than the TC wants them. Asked before every tick() with SectionSource::External.
		/// @details Only for AgOpenGPS over the network (see agopengps.hpp), until it does this over the TC too.
		/// @returns One for each Geometry::sections, or empty when the source is lost. Then the operator goes on, and no
		/// section opens by itself.
		virtual std::optional<std::vector<bool>> external_sections() { return std::nullopt; }

		// --- Virtual Terminal, MANDATORY with Capabilities::virtualTerminal ---

		/// @details The home screen has to show that the machine obeys "Stop all implement operations".
		/// @param[in] language One of languages(). Each one needs its own ObjectPool::version. Keep the object ids the same.
		virtual ObjectPool object_pool(const std::string &language) const
		{
			static_cast<void>(language);
			return {};
		}

		/// @brief A part of the pool, scaled by you to the size of the VT. Only with ObjectPool::ownScaling.
		/// @attention The one function that is called from the CAN thread. Only read things here that don't change.
		/// @param[in] vt Tells the size of the data mask and soft keys, and the fonts it has
		/// @returns false if there is no such part
		virtual bool read_object_pool(const isobus::VirtualTerminalClient &vt, const std::string &language, std::uint32_t offset, std::uint32_t count, std::uint8_t *buffer) const
		{
			static_cast<void>(vt);
			static_cast<void>(language);
			static_cast<void>(offset);
			static_cast<void>(count);
			static_cast<void>(buffer);
			return false;
		}

		/// @brief The VT has just loaded the pool. It shows the values of the pool, so send all of yours again.
		virtual void on_vt_connected() {}

		/// @brief A key, button or input. Start the machine from here only, with ImplementRuntime::request_operation().
		virtual void on_vt_event(const VtEvent &event) { static_cast<void>(event); }

		/// @brief The VT found an error in a mask. The machine is in the safe state already, this is to log or report it.
		virtual void on_vt_screen_error(const VtScreenError &error) { static_cast<void>(error); }

		// --- Auxiliary functions (AUX-N), with Capabilities::auxFunctions ---

		/// @brief The operator moved an input that is assigned to one of your functions, or it repeats its state
		virtual void on_aux_event(const AuxEvent &event) { static_cast<void>(event); }

		/// @brief The assignments saved by save_aux_assignments(). Called once, from start().
		virtual std::vector<AuxDevice> load_aux_assignments() { return {}; }

		/// @brief The operator changed an assignment. Save all of them, so that they are there after a restart.
		virtual void save_aux_assignments(const std::vector<AuxDevice> &devices) { static_cast<void>(devices); }

		// --- Task Controller. The base does the geometry, sections, work state and area, this is for the rest ---

		/// @brief Add your own objects to the device description: tanks, rates, pressures...
		/// @details Use ids from ddop::FIRST_OWN_OBJECT and ddop::FIRST_OWN_ELEMENT, and ddop::add_child().
		/// @param[in] language One of languages(), for the names of your objects
		/// @returns false if an object could not be added, start() fails then
		virtual bool extend_ddop(isobus::DeviceDescriptorObjectPool &pool, const std::string &language) const
		{
			static_cast<void>(pool);
			static_cast<void>(language);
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
