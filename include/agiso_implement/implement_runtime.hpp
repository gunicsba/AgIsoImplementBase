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
#include "isobus/isobus/isobus_shortcut_button_interface.hpp"
#include "isobus/isobus/isobus_speed_distance_messages.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"
#include "isobus/utility/thread_synchronization.hpp"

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

		bool get_operating() const { return operating; }
		bool get_reason_active(SafeReason reason) const;

		/// @brief The operator switches one section on or off. All are on after start().
		/// @details With automatic section control a section works when both the operator and the TC want it.
		void select_section(std::size_t index, bool on);
		bool get_section_selected(std::size_t index) const;

		/// @brief The operator switches automatic section control on or off. The TC can do it too.
		/// @returns true if it is in the requested state now. It needs Geometry::sectionControl and a connected TC
		bool request_automatic_sections(bool on);

		/// @brief Implement::geometry() returns something else than before. Joins the TC again with a new description.
		/// @returns false while the machine is operating, or if the new geometry is not valid. The old one stays then
		bool geometry_changed();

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
		std::shared_ptr<isobus::TaskControllerClient> get_tc() const { return tc; } ///< nullptr without a TC

	private:
		static bool on_tc_read(std::uint16_t element, std::uint16_t ddi, std::int32_t &value, void *parent);
		static bool on_tc_write(std::uint16_t element, std::uint16_t ddi, std::int32_t value, void *parent);

		static std::vector<std::string> check_geometry(const Geometry &geometry, const Capabilities &capabilities);
		void set_functionalities();
		void set_geometry(const Geometry &value);
		void decide_sections(Inputs &in);
		std::int32_t condensed_state(const std::vector<bool> &states, std::size_t group) const;
		bool start_diagnostics(const Identity &identity);
		void start_vt();
		bool start_tc();
		bool tc_read(std::uint16_t element, std::uint16_t ddi, std::int32_t &value);
		bool tc_write(std::uint16_t element, std::uint16_t ddi, std::int32_t value);
		void queue_event(const VtEvent &event);
		void set_reason(SafeReason reason, bool active);
		std::optional<float> read_speed();

		Implement &implement;
		Capabilities capabilities;
		Geometry geometry;
		std::vector<std::string> errors;

		std::shared_ptr<isobus::InternalControlFunction> ecu;
		std::shared_ptr<isobus::PartneredControlFunction> vtPartner;
		std::shared_ptr<isobus::PartneredControlFunction> tcPartner;
		std::unique_ptr<isobus::DiagnosticProtocol> diagnostics;
		std::unique_ptr<isobus::ShortcutButtonInterface> stopButton;
		std::unique_ptr<isobus::SpeedMessagesInterface> speedMessages;
		std::shared_ptr<isobus::VirtualTerminalClient> vt;
		std::shared_ptr<isobus::TaskControllerClient> tc;

		isobus::Mutex eventsMutex; ///< The VT client reports events from the CAN thread
		std::vector<VtEvent> events;

		std::vector<bool> selectedSections; ///< By the operator
		std::vector<bool> tcSections; ///< By the TC
		std::vector<bool> workingSections; ///< The result, as passed to the last tick()
		double area_m2 = 0;

		std::uint32_t activeReasons = 0; ///< One bit per SafeReason
		std::uint32_t lastUpdate_ms = 0;
		std::uint32_t lastSpeed_ms = 0;
		std::uint8_t claimedAddress = 0xFE;
		bool operating = false;
		bool vtConnected = false;
		bool speedSeen = false;
		bool automaticSections = false;
		bool restartTc = false;
		bool started = false;
	};
}

#endif // AGISO_IMPLEMENT_IMPLEMENT_RUNTIME_HPP
