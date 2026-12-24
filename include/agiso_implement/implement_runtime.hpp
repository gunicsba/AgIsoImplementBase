//================================================================================================
/// @file implement_runtime.hpp
///
/// @brief Runs an Implement on the ISOBUS and does what every implement has to do.
//================================================================================================
#ifndef AGISO_IMPLEMENT_IMPLEMENT_RUNTIME_HPP
#define AGISO_IMPLEMENT_IMPLEMENT_RUNTIME_HPP

#include "agiso_implement/implement.hpp"

#include "isobus/isobus/can_internal_control_function.hpp"
#include "isobus/isobus/can_partnered_control_function.hpp"
#include "isobus/isobus/isobus_diagnostic_protocol.hpp"
#include "isobus/isobus/isobus_language_command_interface.hpp"
#include "isobus/isobus/isobus_shortcut_button_interface.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"
#include "isobus/isobus/nmea2000_message_interface.hpp"
#include "isobus/utility/thread_synchronization.hpp"

#include <atomic>
#include <memory>
#include <string>
#include <vector>

namespace agiso
{
	/// @brief Owns the ISOBUS side of one Implement: address, diagnostics, VT, TC, speed and the safe state.
	/// @details Call everything from one thread. The implement must outlive the runtime.
	class ImplementRuntime
	{
	public:
		using TroubleCode = isobus::DiagnosticProtocol::DiagnosticTroubleCode;

		explicit ImplementRuntime(Implement &implementToRun);
		~ImplementRuntime();
		ImplementRuntime(const ImplementRuntime &) = delete;
		ImplementRuntime &operator=(const ImplementRuntime &) = delete;

		/// @brief Lists what is missing from an implement, in words. start() refuses to run until this is empty.
		static std::vector<std::string> check(const Implement &implement);

		/// @brief Joins the bus. The CAN hardware must run already.
		/// @returns false if check() found something, see get_errors()
		bool start(std::uint8_t canPort);

		/// @brief Puts the machine in the safe state and leaves the bus. Also called by the destructor.
		void stop();

		/// @brief Call it every 50 ms or more often. Nothing in it blocks.
		void update();

		/// @brief The operator wants to start or stop the machine.
		/// @attention Starting is only for a deliberate action of the operator, such as a master switch. Never call
		/// it from tick() or tc_write(), or because a connection came back.
		/// @returns true if the machine is now in the requested state. A start is refused while a SafeReason is active
		bool request_operation(bool on);

		/// @brief The operator starts a movement on the standing machine: calibration, test run, filling...
		/// @attention Only for a key that was just pressed, never for one that is still held.
		/// @returns false while operating, moving, or with the stop button pressed. WhileScreenShown also needs the screen
		bool begin_service(Service mode);

		/// @brief The key is still held. Does not start anything
		/// @returns false if the service has ended. The operator has to press the key again then
		bool hold_service();

		/// @brief The key is released, STOP is pressed, or the movement is finished
		void end_service() { service = false; }
		bool get_service() const { return service; }

		bool get_operating() const { return operating; }

		/// @brief The operator tests the machine on the spot: it works as if it moved at this speed.
		/// @details It is used instead of the speed on the bus, and START works without a tractor too. Everything else that stops
		/// the machine still does. The area is not counted. It is off after start(), so don't save it, and it ends by itself,
		/// together with operating, when the tractor or the sensor of the machine reports more than 1 km/h.
		/// @attention The machine really doses while it stands. Offer it in a service menu, never switch it on without the operator.
		/// @param[in] kmh 0 to 50, or empty to switch it off
		/// @returns false if it can't be switched on: the machine moves or is operating. The value can change while operating
		bool simulate_speed(std::optional<float> kmh);
		std::optional<float> get_simulated_speed() const { return simulatedSpeed_kmh; }
		bool get_reason_active(SafeReason reason) const;

		/// @brief The operator switches one section on or off. All are on after start().
		/// @details With automatic section control a section works when both the operator and the TC want it.
		void select_section(std::size_t index, bool on);
		bool get_section_selected(std::size_t index) const;

		/// @brief The operator switches automatic section control on or off. The TC can do it for itself too.
		/// @returns true if it is in the requested state now. It needs Geometry::sectionControl and a working source. To
		/// change from one source to the other, switch it off first
		bool request_automatic_sections(bool on, SectionSource source = SectionSource::TaskController);

		/// @brief Implement::geometry() returns something else than before. Joins the TC again with a new description.
		/// @returns false while the machine is operating, or if the new geometry is not valid. The old one stays then
		bool geometry_changed();

		/// @brief The language the machine uses now, one of Implement::languages()
		std::string get_language() const { return languages.empty() ? "" : languages[languageIndex]; }

		/// @brief The operator wants another language than the one of the VT. Empty: follow the VT.
		/// @details A new language loads the object pool and the device description again, so it waits until the machine stands
		/// @returns false if the machine has no such language
		bool set_language(const std::string &language);

		/// @brief The worked area in m2. Load and save it if it has to survive a restart.
		double get_area() const { return area_m2; }
		void set_area(double value) { area_m2 = value; }

		/// @brief Reports a fault in DM1, or moves it to the previously active ones (DM2).
		bool set_fault(const TroubleCode &code, bool active);

		/// @brief Sends a value of yours to the TC because it changed. It is read with Implement::tc_read()
		void tc_value_changed(std::uint16_t element, std::uint16_t ddi);

		std::vector<std::string> get_errors() const { return errors; }
		std::shared_ptr<isobus::InternalControlFunction> get_control_function() const { return ecu; }
		std::shared_ptr<isobus::VirtualTerminalClient> get_vt() const { return vt; } ///< nullptr without a VT
		/// nullptr without a TC, and with several languages until the language is known. It changes with the geometry and language
		std::shared_ptr<isobus::TaskControllerClient> get_tc() const { return tc; }

	private:
		class VtClient;

		/// Follows a distance counter of the bus
		struct DistanceCounter
		{
			std::optional<std::uint32_t> last;
			std::optional<double> take(std::uint32_t raw);
		};

		/// The last speed message of one kind, as it came. Not with the SpeedMessagesInterface of the stack: it gives 0 for a
		/// speed or a distance that is an error or not available, and a broken sensor is not a standing machine.
		struct SpeedMessage
		{
			std::uint32_t distance_mm = 0xFFFFFFFF;
			std::uint32_t time_ms = 0;
			std::uint16_t speed_mm_s = 0xFFFF;
			std::uint8_t direction = 3;
			std::uint8_t sender = 0xFE;
			bool received = false;
		};
		static void on_speed_message(const isobus::CANMessage &message, void *parent);

		/// The last state of a boolean auxiliary input
		struct AuxInput
		{
			std::uint16_t functionId = 0;
			std::uint16_t inputId = 0;
			std::uint16_t count = 0; ///< Value 2
			std::uint32_t time_ms = 0;
		};

		static bool on_tc_read(std::uint16_t element, std::uint16_t ddi, std::int32_t &value, void *parent);
		static bool on_tc_write(std::uint16_t element, std::uint16_t ddi, std::int32_t value, void *parent);

		static std::vector<std::string> check_geometry(const Geometry &geometry, const Capabilities &capabilities);
		void set_functionalities();
		void set_geometry(const Geometry &value);
		void decide_sections(Inputs &in);
		std::int32_t condensed_state(const std::vector<bool> &states, std::size_t group) const;
		bool start_diagnostics(const Identity &identity);
		void create_vt();
		void begin_vt();
		bool start_tc();
		void update_language(std::uint32_t now_ms);
		std::optional<std::size_t> wanted_language(std::uint32_t now_ms);
		void queue_aux(const isobus::VirtualTerminalClient::AuxiliaryFunctionEvent &event);
		void save_aux();
		void update_service(std::uint32_t now_ms);
		bool tc_read(std::uint16_t element, std::uint16_t ddi, std::int32_t &value);
		bool tc_write(std::uint16_t element, std::uint16_t ddi, std::int32_t value);
		void queue_event(const VtEvent &event);
		void set_reason(SafeReason reason, bool active);
		SpeedSources read_speeds();
		void read_speed(Inputs &in);
		bool get_moving(const SpeedSources &speeds) const;

		Implement &implement;
		Capabilities capabilities;
		Geometry geometry;
		std::vector<std::string> errors;

		std::shared_ptr<isobus::InternalControlFunction> ecu;
		std::shared_ptr<isobus::PartneredControlFunction> vtPartner;
		std::shared_ptr<isobus::PartneredControlFunction> tcPartner;
		std::unique_ptr<isobus::DiagnosticProtocol> diagnostics;
		std::unique_ptr<isobus::ShortcutButtonInterface> stopButton;
		std::unique_ptr<isobus::NMEA2000MessageInterface> gpsMessages;
		std::unique_ptr<isobus::LanguageCommandInterface> languageMessages; ///< Only with several languages
		std::shared_ptr<isobus::VirtualTerminalClient> vt;
		std::shared_ptr<isobus::TaskControllerClient> tc;

		isobus::Mutex eventsMutex; ///< The VT client reports events from the CAN thread
		std::vector<VtEvent> events;
		std::vector<AuxEvent> auxEvents;
		std::vector<VtScreenError> screenErrors;
		std::vector<AuxInput> auxInputs;
		std::vector<AuxDevice> auxDevices; ///< Also used by the VT client from the CAN thread
		bool auxChanged = false;

		std::vector<std::string> languages; ///< Does not change after start()
		std::atomic<std::size_t> languageIndex{ 0 }; ///< The CAN thread reads it for the object pool
		std::optional<std::size_t> forcedLanguage;
		bool languageKnown = false;
		std::uint32_t languageWait_ms = 0; ///< Since when we wait for the language of the VT
		std::uint32_t languageRequest_ms = 0;
		bool languageVtSeen = false;

		std::vector<bool> selectedSections; ///< By the operator
		std::vector<bool> tcSections; ///< By the TC
		std::vector<bool> externalSections; ///< By Implement::external_sections()
		std::vector<bool> workingSections; ///< The result, as passed to the last tick()
		double area_m2 = 0;

		std::uint32_t activeReasons = 0; ///< One bit per SafeReason
		std::uint32_t lastUpdate_ms = 0;
		std::uint32_t lastSpeed_ms = 0;
		std::uint8_t claimedAddress = 0xFE;
		std::uint8_t speedPort = 0;
		std::uint32_t serviceHeld_ms = 0;
		SpeedMessage machineSelectedMessage, groundMessage, wheelMessage; ///< protected by eventsMutex
		DistanceCounter machineSelectedDistance, groundDistance, wheelDistance;
		float currentSpeed_kmh = 0; ///< the real one
		std::optional<float> simulatedSpeed_kmh;
		SpeedSources lastSpeeds;
		SectionSource sectionSource = SectionSource::Operator;
		Service serviceMode = Service::WhileHeld;
		std::optional<std::uint32_t> lifted_ms; ///< since when the machine is lifted
		bool service = false;
		bool screenShown = false;
		bool operating = false;
		bool vtConnected = false;
		bool speedSeen = false;
		bool restartTc = false;
		bool started = false;
	};
}

#endif // AGISO_IMPLEMENT_IMPLEMENT_RUNTIME_HPP
