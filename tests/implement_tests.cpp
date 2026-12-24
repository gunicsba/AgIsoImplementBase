// Runs an implement on a virtual bus, against the VT server and TC server of AgIsoStack++, a tractor, a stop
// button and a diagnostic tool. Port 0 is the implement, port 1 all the others.
//   ImplementTests <test>
#include "agiso_implement/agopengps.hpp"
#include "agiso_implement/implement_runtime.hpp"
#include "device_description.hpp"
#include "machine.hpp"
#include "pool.hpp"

#include "isobus/isobus/isobus_speed_distance_messages.hpp"
#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_parameter_group_number_request_protocol.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isobus/isobus/isobus_task_controller_server.hpp"
#include "isobus/isobus/isobus_virtual_terminal_server.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <sstream>
#include <map>
#include <mutex>
#include <thread>

using namespace isobus;
using agiso::SafeReason;
using Clock = std::chrono::steady_clock;

namespace
{
	int failures = 0;

	void check(bool ok, const std::string &what)
	{
		std::cout << (ok ? "ok      " : "FAILED  ") << what << std::endl;
		failures += ok ? 0 : 1;
	}

	// --- The implements under test ---------------------------------------------------------------

	class TestImplement : public agiso::Implement
	{
	public:
		agiso::Identity identity() const override { return id; }
		agiso::Capabilities capabilities() const override { return can; }
		void enter_safe_state(SafeReason reason) override { reasons.push_back(reason); }
		void tick(const agiso::Inputs &in) override
		{
			last = in;
			distance_m += in.distance_m;
			time_s += in.elapsed_s;
		}
		std::vector<std::string> languages() const override { return spoken; }
		agiso::ObjectPool object_pool(const std::string &language) const override
		{
			// The pool of the template, the version tells the languages apart
			return withPool ? agiso::ObjectPool{ pool::DATA, sizeof(pool::DATA), "T-" + language } : agiso::ObjectPool();
		}
		std::string translate(const std::string &text, const std::string &language) const override { return ("hu" == language) && ("Boom" == text) ? "Keret" : text; }
		std::optional<agiso::Speed> own_speed() override { return ownSpeed; }
		std::vector<agiso::SpeedSource> speed_order() const override { return order; }
		std::optional<std::vector<bool>> external_sections() override { return external; }
		void on_vt_screen_error(const agiso::VtScreenError &error) override { screenErrors.push_back(error); }
		void on_aux_event(const agiso::AuxEvent &event) override
		{
			auxEvents++;
			lastAux = event;
			activations += event.activated ? 1 : 0;
		}
		std::vector<agiso::AuxDevice> load_aux_assignments() override { return savedAux; }
		void save_aux_assignments(const std::vector<agiso::AuxDevice> &devices) override { savedAux = devices; }
		agiso::Geometry geometry() const override { return shape; }
		bool read_work_switch() override { return lowered; }
		void on_address_claimed(std::uint8_t value) override { address = value; }

		static agiso::Identity complete_identity()
		{
			agiso::Identity id;
			id.manufacturerCode = 1407;
			id.identityNumber = 42;
			id.deviceClass = 6;
			id.functionCode = static_cast<std::uint8_t>(NAME::Function::RateControl);
			id.partNumber = "PART-7";
			id.serialNumber = "SERIAL-8";
			id.manufacturerName = "Maker";
			id.hardwareId = "HW-9";
			id.softwareVersion = "1.2.3";
			id.productCode = "PRODUCT-1";
			id.productBrand = "Brand";
			id.productModel = "Model";
			return id;
		}

		agiso::Identity id = complete_identity();
		agiso::Capabilities can;
		agiso::Geometry shape;
		bool lowered = true;
		std::vector<SafeReason> reasons;
		agiso::Inputs last;
		double distance_m = 0, time_s = 0; ///< sums of the ticks
		bool withPool = true;
		std::vector<std::string> spoken = { "en" };
		std::optional<agiso::Speed> ownSpeed;
		std::vector<agiso::SpeedSource> order = { agiso::SpeedSource::Own, agiso::SpeedSource::MachineSelected, agiso::SpeedSource::Ground, agiso::SpeedSource::Wheel };
		std::optional<std::vector<bool>> external;
		std::vector<agiso::VtScreenError> screenErrors;
		std::vector<agiso::AuxDevice> savedAux;
		agiso::AuxEvent lastAux;
		int auxEvents = 0, activations = 0;
		std::uint8_t address = 0xFE;
	};

	class TestHal : public Hal
	{
	public:
		void set_section_valve(std::size_t index, bool value) override { valves[index] = value; }
		bool get_work_switch() override { return lowered; }
		std::string open() const
		{
			std::string text;
			for (bool valve : valves)
			{
				text += valve ? '1' : '0';
			}
			return text;
		}
		bool lowered = true;

	private:
		std::array<bool, Machine::SECTIONS> valves{ { true, true, true, true } }; // so that a safe state that does nothing is noticed
	};

	// --- The other side of the bus -----------------------------------------------------------------

	using Client = std::shared_ptr<VirtualTerminalServerManagedWorkingSet>;

	class TestVt : public VirtualTerminalServer
	{
	public:
		explicit TestVt(std::shared_ptr<InternalControlFunction> cf) :
		  VirtualTerminalServer(cf) {}
		using VirtualTerminalServer::update;
		~TestVt() override { join_parsing_threads(); }
		bool get_is_enough_memory(std::uint32_t) const override { return true; }
		VTVersion get_version() const override { return VTVersion::Version4; }
		std::uint8_t get_number_of_navigation_soft_keys() const override { return 0; }
		std::uint8_t get_soft_key_descriptor_x_pixel_width() const override { return 60; }
		std::uint8_t get_soft_key_descriptor_y_pixel_height() const override { return 60; }
		std::uint8_t get_number_of_possible_virtual_soft_keys_in_soft_key_mask() const override { return 64; }
		std::uint8_t get_number_of_physical_soft_keys() const override { return 12; }
		std::uint16_t get_data_mask_area_size_x_pixels() const override { return 480; }
		std::uint16_t get_data_mask_area_size_y_pixels() const override { return 480; }
		void suspend_working_set(Client, std::uint8_t, std::uint16_t, std::uint16_t, std::uint8_t) override {}
		SupportedWideCharsErrorCode get_supported_wide_chars(std::uint8_t, std::uint16_t, std::uint16_t, std::uint8_t &count, std::vector<std::uint8_t> &) override
		{
			count = 0;
			return SupportedWideCharsErrorCode::AnyOtherError;
		}
		std::vector<std::array<std::uint8_t, 7>> get_versions(NAME) override { return {}; }
		std::vector<std::array<std::uint8_t, 32>> get_extended_versions(NAME) override { return {}; }
		std::vector<std::uint8_t> get_supported_objects() const override
		{
			std::vector<std::uint8_t> all;
			for (std::uint8_t i = 0; i < 30; i++)
			{
				all.push_back(i);
			}
			return all;
		}
		std::vector<std::uint8_t> load_version(const std::vector<std::uint8_t> &, NAME) override { return {}; }
		bool save_version(const std::vector<std::uint8_t> &, const std::vector<std::uint8_t> &label, NAME) override
		{
			savedVersion.assign(label.begin(), label.end());
			return true;
		}
		bool delete_version(const std::vector<std::uint8_t> &, NAME) override { return true; }
		bool delete_all_versions(std::uint8_t, NAME) override { return true; }
		bool delete_object_pool(NAME) override { return true; }
		void handle_unexpected_working_set_shutdown(Client, UnexpectedShutdownReason) override {}
		std::uint16_t abort_input(Client) override { return NULL_OBJECT_ID; }

		void press(std::uint16_t object, std::uint8_t code)
		{
			if (!managedWorkingSetList.empty())
			{
				send_soft_key_activation_message(KeyActivationCode::ButtonPressedOrLatched, object, pool::DM_MAIN, code, managedWorkingSetList.front()->get_control_function());
			}
		}
		void set_language(const std::string &language)
		{
			languageCommandInterface.set_language_code(language);
			languageCommandInterface.set_country_code("  ");
			languageCommandInterface.send_language_command();
		}
		/// Which machine is on the screen
		void show(std::uint8_t address)
		{
			activeWorkingSet = nullptr; // or the server puts the address of this one back
			activeWorkingSetMasterAddress = address;
		}
		std::string savedVersion;
		std::string text(std::uint16_t object) const
		{
			auto string = managedWorkingSetList.empty() ? nullptr : std::dynamic_pointer_cast<OutputString>(managedWorkingSetList.front()->get_object_by_id(object));
			return string ? string->get_value() : "";
		}
	};

	class TestTc : public TaskControllerServer
	{
	public:
		explicit TestTc(std::shared_ptr<InternalControlFunction> cf) :
		  TaskControllerServer(cf, 1, 16, 1, TaskControllerOptions().with_documentation()) {}
		bool activate_object_pool(std::shared_ptr<ControlFunction> cf, ObjectPoolActivationError &, ObjectPoolErrorCodes &, std::uint16_t &, std::uint16_t &) override
		{
			DeviceDescriptorObjectPool parsed;
			poolGood = parsed.deserialize_binary_object_pool(ddop, cf->get_NAME());
			client = cf;
			return poolGood;
		}
		bool change_designator(std::shared_ptr<ControlFunction>, std::uint16_t, const std::vector<std::uint8_t> &) override { return true; }
		bool deactivate_object_pool(std::shared_ptr<ControlFunction>) override { return true; }
		bool delete_device_descriptor_object_pool(std::shared_ptr<ControlFunction>, ObjectPoolDeletionErrors &) override { return true; }
		bool get_is_stored_device_descriptor_object_pool_by_structure_label(std::shared_ptr<ControlFunction>, const std::vector<std::uint8_t> &, const std::vector<std::uint8_t> &) override { return false; }
		bool get_is_stored_device_descriptor_object_pool_by_localization_label(std::shared_ptr<ControlFunction>, const std::array<std::uint8_t, 7> &) override { return false; }
		bool get_is_enough_memory_available(std::uint32_t) override { return true; }
		void identify_task_controller(std::uint8_t) override {}
		void on_client_timeout(std::shared_ptr<ControlFunction>) override {}
		void on_process_data_acknowledge(std::shared_ptr<ControlFunction>, std::uint16_t, std::uint16_t, std::uint8_t, ProcessDataCommands) override {}
		void on_client_version_received(std::shared_ptr<ControlFunction>, std::uint8_t) override {}
		bool on_value_command(std::shared_ptr<ControlFunction>, std::uint16_t ddi, std::uint16_t element, std::int32_t value, std::uint8_t &) override
		{
			values[{ element, ddi }] = value;
			return true;
		}
		bool store_device_descriptor_object_pool(std::shared_ptr<ControlFunction>, const std::vector<std::uint8_t> &data, bool append) override
		{
			if (!append)
			{
				ddop.clear();
			}
			ddop.insert(ddop.end(), data.begin(), data.end());
			return true;
		}

		std::vector<std::uint8_t> ddop;
		bool poolGood = false;
		std::shared_ptr<ControlFunction> client;
		std::map<std::pair<std::uint16_t, std::uint16_t>, std::int32_t> values;
	};

	/// The bus, with the parts that a test switches on
	class Rig
	{
	public:
		explicit Rig(agiso::Implement &implement) :
		  runtime(implement)
		{
			CANHardwareInterface::set_number_of_can_channels(2, 400);
			for (std::uint8_t port = 0; port < 2; port++)
			{
				CANHardwareInterface::assign_can_channel_frame_handler(port, std::make_shared<VirtualCANPlugin>("bus"));
			}
			CANHardwareInterface::start();
			tool = claim(NAME::Function::OffBoardDiagnosticServiceTool, 0xF9);
			run_until([this]() { return tool->get_address_valid(); }, 3000);
		}
		~Rig()
		{
			runtime.stop();
			vt.reset();
			tc.reset();
			button.reset();
			tractor.reset();
			CANHardwareInterface::stop();
		}

		static std::shared_ptr<InternalControlFunction> claim(NAME::Function function, std::uint8_t address)
		{
			NAME name(0);
			name.set_arbitrary_address_capable(true);
			name.set_industry_group(2);
			name.set_function_code(static_cast<std::uint8_t>(function));
			name.set_identity_number(address);
			name.set_manufacturer_code(1407);
			name.set_ecu_instance(0);
			return CANNetworkManager::CANNetwork.create_internal_control_function(name, 1, address);
		}

		void add_tractor(float kmh)
		{
			if (!tractorEcu)
			{
				tractorEcu = claim(NAME::Function::TractorECU, 0xF0);
			}
			tractor = std::make_unique<SpeedMessagesInterface>(tractorEcu, false, true, false, false);
			tractor->initialize();
			tractor->wheelBasedSpeedTransmitData.set_machine_speed(static_cast<std::uint16_t>(kmh / 0.0036f));
			tractor->wheelBasedSpeedTransmitData.set_machine_distance(0);
			tractor->wheelBasedSpeedTransmitData.set_machine_direction_of_travel(MachineDirection::Forward);
		}
		void add_button()
		{
			button = std::make_unique<ShortcutButtonInterface>(claim(NAME::Function::OperatorControlsMachineSpecific, 0xE0), true);
			button->initialize();
			set_button(false);
		}
		void set_button(bool stop)
		{
			using State = ShortcutButtonInterface::StopAllImplementOperationsState;
			button->set_stop_all_implement_operations_state(stop ? State::StopImplementOperations : State::PermitAllImplementsToOperationOn);
		}
		void add_vt()
		{
			vtEcu = claim(NAME::Function::VirtualTerminal, 0x26);
			vt = std::make_unique<TestVt>(vtEcu);
			vt->initialize();
		}
		void add_tc()
		{
			tc = std::make_unique<TestTc>(claim(NAME::Function::TaskController, 0xF7));
			tc->initialize();
		}

		/// Sends to the implement, or to everybody
		void send(std::shared_ptr<InternalControlFunction> source, std::uint32_t pgn, const std::vector<std::uint8_t> &data, bool toAll = false) const
		{
			CANNetworkManager::CANNetwork.send_can_message(pgn, data.data(), static_cast<std::uint32_t>(data.size()), source, toAll ? nullptr : remote_implement());
		}

		void step()
		{
			runtime.update();
			if (vt && vtAlive)
			{
				vt->update();
			}
			if (tc && tcAlive)
			{
				tc->update();
			}
			if (button)
			{
				button->update();
			}
			if (tractor)
			{
				tractor->update();
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
		void run(int ms)
		{
			run_until([]() { return false; }, ms);
		}
		/// @returns the time it took in ms, or -1 if it did not happen
		long run_until(const std::function<bool()> &done, int timeout_ms)
		{
			const auto begin = Clock::now();
			auto passed = [&begin]() { return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - begin).count(); };
			while (passed() < timeout_ms)
			{
				step();
				if (done())
				{
					return static_cast<long>(passed());
				}
			}
			return -1;
		}
		/// The implement, as the other side of the bus sees it
		std::shared_ptr<ControlFunction> remote_implement() const
		{
			for (const auto &cf : CANNetworkManager::CANNetwork.get_control_functions(false))
			{
				if ((1 == cf->get_can_port()) && cf->get_address_valid() && (cf->get_NAME() == runtime.get_control_function()->get_NAME()))
				{
					return cf;
				}
			}
			return nullptr;
		}

		agiso::ImplementRuntime runtime;
		std::shared_ptr<InternalControlFunction> tool;
		std::shared_ptr<InternalControlFunction> tractorEcu;
		std::shared_ptr<InternalControlFunction> vtEcu;
		std::unique_ptr<TestVt> vt;
		std::unique_ptr<TestTc> tc;
		std::unique_ptr<ShortcutButtonInterface> button;
		std::unique_ptr<SpeedMessagesInterface> tractor;
		bool vtAlive = true;
		bool tcAlive = true;
	};

	/// Collects what the implement sends to the diagnostic tool
	class Replies
	{
	public:
		explicit Replies(std::vector<std::uint32_t> pgnsToWatch) :
		  pgns(std::move(pgnsToWatch))
		{
			for (std::uint32_t pgn : pgns)
			{
				CANNetworkManager::CANNetwork.add_any_control_function_parameter_group_number_callback(pgn, on_message, this);
			}
		}
		~Replies()
		{
			for (std::uint32_t pgn : pgns)
			{
				CANNetworkManager::CANNetwork.remove_any_control_function_parameter_group_number_callback(pgn, on_message, this);
			}
		}
		bool has(std::uint32_t pgn) const
		{
			const std::lock_guard<std::mutex> lock(mutex);
			return 0 != messages.count(pgn);
		}
		std::string text(std::uint32_t pgn) const
		{
			const std::lock_guard<std::mutex> lock(mutex);
			const auto found = messages.find(pgn);
			return (messages.end() == found) ? "" : std::string(found->second.begin(), found->second.end());
		}
		void clear()
		{
			const std::lock_guard<std::mutex> lock(mutex);
			messages.clear();
		}

	private:
		static void on_message(const CANMessage &message, void *parent)
		{
			if (1 == message.get_can_port_index())
			{
				auto &self = *static_cast<Replies *>(parent);
				const std::lock_guard<std::mutex> lock(self.mutex);
				std::vector<std::uint8_t> data;
				for (std::uint32_t i = 0; i < message.get_data_length(); i++)
				{
					data.push_back(message.get_uint8_at(i));
				}
				self.messages[message.get_identifier().get_parameter_group_number()] = data;
			}
		}
		const std::vector<std::uint32_t> pgns;
		mutable std::mutex mutex;
		std::map<std::uint32_t, std::vector<std::uint8_t>> messages;
	};

	std::size_t count(const std::vector<SafeReason> &reasons, SafeReason reason)
	{
		std::size_t found = 0;
		for (SafeReason r : reasons)
		{
			found += (r == reason) ? 1 : 0;
		}
		return found;
	}

	// --- The tests -----------------------------------------------------------------------------------

	void test_contract()
	{
		struct Case
		{
			const char *what;
			std::function<void(TestImplement &)> damage;
		};
		const std::vector<Case> cases = {
			{ "manufacturer code", [](TestImplement &i) { i.id.manufacturerCode.reset(); } },
			{ "identity number", [](TestImplement &i) { i.id.identityNumber.reset(); } },
			{ "identity number of 22 bits", [](TestImplement &i) { i.id.identityNumber = 1U << 21; } },
			{ "device class", [](TestImplement &i) { i.id.deviceClass.reset(); } },
			{ "serial number", [](TestImplement &i) { i.id.serialNumber.clear(); } },
			{ "software version", [](TestImplement &i) { i.id.softwareVersion.clear(); } },
			{ "part number without '*'", [](TestImplement &i) { i.id.partNumber = "A*B"; } },
			{ "object pool for the VT", [](TestImplement &i) { i.can.virtualTerminal = true; i.withPool = false; } },
			{ "geometry for the TC", [](TestImplement &i) { i.can.taskController = true; } },
			{ "language", [](TestImplement &i) { i.spoken.clear(); } },
			{ "language of two letters", [](TestImplement &i) { i.spoken = { "eng" }; } },
			{ "VT for the auxiliary functions", [](TestImplement &i) { i.can.auxFunctions = { agiso::AuxType::BooleanMomentary }; } },
			{ "Geometry::workSwitch, because of Capabilities::groundDrive", [](TestImplement &i) { i.can.groundDrive = true; } },
			{ "machine that only documents", [](TestImplement &i) { i.can.documentationOnly = true; i.can.rateChannels = 1; } },
			{ "section width", [](TestImplement &i) { i.shape.sections.resize(2); } },
		};
		for (const auto &c : cases)
		{
			TestImplement implement;
			c.damage(implement);
			agiso::ImplementRuntime runtime(implement);
			check(!runtime.start(0) && !runtime.get_errors().empty(), std::string("does not start without a ") + c.what);
			check(!runtime.request_operation(true), "  and can't be switched on");
		}
		TestImplement good;
		agiso::ImplementRuntime runtime(good);
		check(runtime.start(0), "a complete implement starts");
		check((1 == good.reasons.size()) && (SafeReason::Startup == good.reasons[0]), "it begins in the safe state");
		check(!runtime.request_operation(true), "it can't be switched on before it has an address");
		runtime.stop();
		check(1 == count(good.reasons, SafeReason::Shutdown), "it ends in the safe state");
	}

	void test_diagnostics()
	{
		// Every message that ISO 11783-12 Annex B wants on request
		const std::vector<std::pair<std::uint32_t, const char *>> required = {
			{ 0xFDC5, "ECU identification" },
			{ 0xFEDA, "software identification" },
			{ 0xFC8D, "product identification" },
			{ 0xFC8E, "functionalities" },
			{ 0xFD42, "compliance certification" },
			{ 0xFD32, "diagnostic protocol" },
			{ 0xFECB, "previously active faults (DM2)" },
		};
		TestImplement implement;
		implement.can.safeStateWithoutTractorSpeed = false;
		Rig rig(implement);
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return nullptr != rig.remote_implement(); }, 5000) >= 0, "is on the bus");
		rig.run(500);
		check(implement.address == rig.runtime.get_control_function()->get_address(), "reports its address to be saved");

		std::vector<std::uint32_t> pgns;
		for (const auto &r : required)
		{
			pgns.push_back(r.first);
		}
		Replies replies(pgns);
		for (const auto &r : required)
		{
			ParameterGroupNumberRequestProtocol::request_parameter_group_number(r.first, rig.tool, rig.remote_implement());
			check(rig.run_until([&]() { return replies.has(r.first); }, 2500) >= 0, std::string("answers: ") + r.second);
		}
		check(replies.text(0xFDC5).find("PART-7*SERIAL-8*") == 0, "ECU identification has the part and serial number");
		check(replies.text(0xFDC5).find("*Maker*HW-9*") != std::string::npos, "  and the maker and hardware id");
		check(replies.text(0xFEDA).find("1.2.3*") != std::string::npos, "software identification has the version");
		check(replies.text(0xFC8D) == "PRODUCT-1*Brand*Model*", "product identification is complete");
		// FF, then the number of functionalities: minimum control function and the stop button, nothing that is not there
		const std::string functionalities = replies.text(0xFC8E);
		check((functionalities.size() > 2) && ('\xFF' == functionalities[0]) && (2 == functionalities[1]), "functionalities lists only what the implement has");
	}

	void test_faults()
	{
		TestImplement implement;
		implement.can.safeStateWithoutTractorSpeed = false;
		Rig rig(implement);
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return nullptr != rig.remote_implement(); }, 5000) >= 0, "is on the bus");
		const agiso::ImplementRuntime::TroubleCode code(520192, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::AmberWarningLampSolid);
		// SPN 520192 = 0x7F000, FMI 31: bytes 00 F0 FF
		const std::string onTheBus("\x00\xF0\xFF", 3);
		Replies replies({ 0xFECA, 0xFECB });
		check(rig.runtime.set_fault(code, true), "takes a fault");
		check(rig.run_until([&]() { return replies.text(0xFECA).find(onTheBus) != std::string::npos; }, 3000) >= 0, "sends it in DM1");
		check(rig.runtime.set_fault(code, false), "clears the fault");
		check(rig.run_until([&]() { return replies.has(0xFECA) && (replies.text(0xFECA).find(onTheBus) == std::string::npos); }, 3000) >= 0, "DM1 is empty again");
		ParameterGroupNumberRequestProtocol::request_parameter_group_number(0xFECB, rig.tool, rig.remote_implement());
		check(rig.run_until([&]() { return replies.text(0xFECB).find(onTheBus) != std::string::npos; }, 2500) >= 0, "it is in DM2 now");
	}

	void test_vt_loss()
	{
		TestHal hal;
		Machine machine(hal);
		Rig rig(machine);
		rig.add_tractor(10.0f);
		rig.add_vt();
		check(rig.runtime.start(0), "the template starts");
		check("0000" == hal.open(), "with the valve closed");
		check(rig.run_until([&]() { return rig.runtime.get_vt()->get_is_connected(); }, 20000) >= 0, "the VT takes the object pool");
		check(rig.run_until([&]() { return !rig.runtime.get_reason_active(SafeReason::VtLost); }, 1000) >= 0, "the VT is no reason to stop any more");
		rig.run(500);
		check("0000" == hal.open(), "a connection does not start the machine");

		rig.vt->press(pool::KEY_START, pool::CODE_START);
		check(rig.run_until([&]() { return "1111" == hal.open(); }, 1000) >= 0, "START opens the valve");
		check(rig.run_until([&]() { return 0 == rig.vt->text(pool::STR_STATE).find("WORKING"); }, 1500) >= 0, "the screen says so");
		rig.vt->press(pool::KEY_STOP, pool::CODE_STOP);
		check(rig.run_until([&]() { return "0000" == hal.open(); }, 1000) >= 0, "STOP closes it");
		rig.vt->press(pool::KEY_START, pool::CODE_START);
		check(rig.run_until([&]() { return "1111" == hal.open(); }, 1000) >= 0, "START again");

		rig.vtAlive = false;
		const long time = rig.run_until([&]() { return "0000" == hal.open(); }, 6000);
		std::cout << "        valve closed " << time << " ms after the VT went silent" << std::endl;
		// 3 s after the last VT Status, which was sent up to 1 s before the VT went silent
		check((time >= 1900) && (time <= 3300), "the valve closes 3 s after the last VT Status message");
		check(!rig.runtime.request_operation(true), "the machine can't be started without the VT");

		rig.vtAlive = true;
		check(rig.run_until([&]() { return !rig.runtime.get_reason_active(SafeReason::VtLost); }, 20000) >= 0, "the VT is back");
		rig.run(1000);
		check("0000" == hal.open(), "the machine stays off until the operator starts it");
		rig.vt->press(pool::KEY_START, pool::CODE_START);
		check(rig.run_until([&]() { return "1111" == hal.open(); }, 1000) >= 0, "START works again");
		rig.runtime.stop();
		check("0000" == hal.open(), "stop() closes the valve");
	}

	void test_stop_button()
	{
		TestImplement implement;
		Rig rig(implement);
		rig.add_tractor(10.0f);
		rig.add_button();
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return rig.runtime.request_operation(true); }, 5000) >= 0, "can be switched on");
		rig.run(1500);
		check(implement.last.operating, "keeps running while the button permits it");
		rig.set_button(true);
		const long time = rig.run_until([&]() { return !implement.last.operating; }, 2000);
		// A busy PC takes up to 300 ms. The button repeats its state every 1 s, so this still proves that the first message is enough
		check((time >= 0) && (time < 600), "stops at once with the button: " + std::to_string(time) + " ms");
		check(1 == count(implement.reasons, SafeReason::StopAll), "enters the safe state once");
		check(!rig.runtime.request_operation(true), "can't be started while the button is pressed");
		rig.set_button(false);
		check(rig.run_until([&]() { return !rig.runtime.get_reason_active(SafeReason::StopAll); }, 2000) >= 0, "the button is released");
		rig.run(1500);
		check(!implement.last.operating, "a released button does not restart the machine");
		check(rig.runtime.request_operation(true), "the operator can");
	}

	void test_tractor_loss()
	{
		TestImplement implement;
		Rig rig(implement);
		check(rig.runtime.start(0), "starts");
		rig.run(2000);
		check(!rig.runtime.request_operation(true), "can't be switched on without a tractor");
		rig.add_tractor(10.0f);
		check(rig.run_until([&]() { return implement.last.speed_kmh.has_value(); }, 3000) >= 0, "sees the speed");
		check(implement.last.speed_kmh.has_value() && (implement.last.speed_kmh.value() > 9.9f) && (implement.last.speed_kmh.value() < 10.1f), "it is 10 km/h");
		check(rig.runtime.request_operation(true), "can be switched on");
		rig.run(500);

		rig.tractor.reset();
		rig.run(800);
		check(implement.last.operating, "a short gap in the speed does not stop it");
		rig.add_tractor(10.0f);
		rig.run(500);
		check(implement.last.operating && implement.last.speed_kmh.has_value(), "and the speed is back");

		rig.tractor.reset();
		const long time = rig.run_until([&]() { return !implement.last.operating; }, 4000);
		check((time >= 1400) && (time <= 2100), "stops when the speed is gone for 1.5 s");
		check(1 == count(implement.reasons, SafeReason::TractorLost), "enters the safe state once");
		rig.add_tractor(10.0f);
		rig.run(1000);
		check(!implement.last.operating, "does not restart by itself");
	}

	void test_sections()
	{
		TestImplement implement;
		implement.shape.sections = { { 2000 }, { 3000 }, { 4000 } };
		implement.shape.workSwitch = true;
		implement.lowered = false;
		using Sections = std::vector<bool>;
		Rig rig(implement);
		rig.add_tractor(36.0f); // 10 m/s
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return rig.runtime.request_operation(true); }, 5000) >= 0, "can be switched on");
		rig.run(200);
		check(Sections({ false, false, false }) == implement.last.sections, "a lifted machine does not work");
		check(0 == rig.runtime.get_area(), "and counts no area");
		implement.lowered = true;
		rig.run(20);
		check(Sections({ true, true, true }) == implement.last.sections, "lowered it does");
		rig.runtime.select_section(1, false);
		rig.run(20);
		check(Sections({ true, false, true }) == implement.last.sections, "the operator switches the middle section off");

		rig.runtime.set_area(0);
		const auto begin = Clock::now();
		rig.run(1000);
		const double expected = std::chrono::duration<double>(Clock::now() - begin).count() * 10.0 * 6.0;
		check(std::abs(rig.runtime.get_area() - expected) < expected * 0.05, "the area counts only the 6 m that work");

		check(!rig.runtime.request_automatic_sections(true), "no automatic sections without a TC");
		check(!rig.runtime.geometry_changed(), "the geometry can't change while it works");
		rig.runtime.request_operation(false);
		implement.shape.sections = { { 1000 }, { 0 } };
		check(!rig.runtime.geometry_changed(), "nor to something impossible");
		implement.shape.sections = { { 1000 }, { 1000 } };
		check(rig.runtime.geometry_changed(), "but it can to two sections");
		rig.runtime.request_operation(true);
		rig.run(20);
		check(Sections({ true, true }) == implement.last.sections, "and both work");
	}

	/// The template, with a boom that can be moved
	class MovableMachine : public Machine
	{
	public:
		using Machine::Machine;
		agiso::Geometry geometry() const override
		{
			agiso::Geometry g = Machine::geometry();
			g.boomX_mm = boomX_mm;
			return g;
		}
		std::int32_t boomX_mm = -1500;
	};

	/// The template with a tractor, a VT and a TC
	struct TaskRig
	{
		TaskRig() :
		  machine(hal), rig(machine)
		{
			rig.add_tractor(10.0f);
			rig.add_vt();
			rig.add_tc();
			check(rig.runtime.start(0), "the template starts");
			check(rig.run_until([&]() { return rig.runtime.get_tc()->get_is_connected() && (nullptr != rig.tc->client); }, 30000) >= 0, "the TC takes the device description");
			check(rig.tc->poolGood, "and can read it");
			check(rig.run_until([&]() { return !rig.runtime.get_reason_active(SafeReason::VtLost); }, 10000) >= 0, "the VT is there");
		}
		void press_start()
		{
			rig.vt->press(pool::KEY_START, pool::CODE_START);
			check(rig.run_until([&]() { return "1111" == hal.open(); }, 1000) >= 0, "START opens the valves");
		}
		TestHal hal;
		MovableMachine machine;
		Rig rig;
	};

	void test_tc_values()
	{
		const auto area = static_cast<std::uint16_t>(DataDescriptionIndex::TotalArea);
		const auto workState = static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkState);
		TaskRig task;
		Rig &rig = task.rig;
		TestHal &hal = task.hal;
		Machine &machine = task.machine;
		if (nullptr == rig.tc->client)
		{
			return;
		}
		rig.tc->send_set_value(rig.tc->client, area, agiso::ddop::BOOM_ELEMENT, 12345);
		rig.run(500);
		rig.tc->send_request_value(rig.tc->client, area, agiso::ddop::BOOM_ELEMENT);
		rig.run_until([&]() { return 0 != rig.tc->values.count({ agiso::ddop::BOOM_ELEMENT, area }); }, 2000);
		check(12345 == rig.tc->values[{ agiso::ddop::BOOM_ELEMENT, area }], "the TC can set and read the area");
		rig.tc->send_set_value(rig.tc->client, workState, agiso::ddop::DEVICE_ELEMENT, 1);
		rig.run(500);
		check("0000" == hal.open(), "the TC can't start the machine");

		rig.vt->press(pool::KEY_START, pool::CODE_START);
		check(rig.run_until([&]() { return "1111" == hal.open(); }, 1000) >= 0, "START opens the valve");
		rig.tc->send_request_value(rig.tc->client, workState, agiso::ddop::DEVICE_ELEMENT);
		check(rig.run_until([&]() { return 1 == rig.tc->values[{ agiso::ddop::DEVICE_ELEMENT, workState }]; }, 2000) >= 0, "the TC sees that it works");

		const auto rate = static_cast<std::uint16_t>(DataDescriptionIndex::SetpointVolumePerAreaApplicationRate);
		rig.tc->send_set_value(rig.tc->client, rate, Machine::TANK_ELEMENT, 15000);
		check(rig.run_until([&]() { return 15000 == machine.get_target_rate(); }, 1000) >= 0, "the TC sets the machine's own rate");
	}

	void test_tc_sections()
	{
		TaskRig task;
		Rig &rig = task.rig;
		TestHal &hal = task.hal;
		if (nullptr == rig.tc->client)
		{
			return;
		}
		task.press_start();
		const auto automatic = static_cast<std::uint16_t>(DataDescriptionIndex::SectionControlState);
		const auto setSections = static_cast<std::uint16_t>(DataDescriptionIndex::SetpointCondensedWorkState1_16);
		const auto actualSections = static_cast<std::uint16_t>(DataDescriptionIndex::ActualCondensedWorkState1_16);
		rig.tc->send_set_value(rig.tc->client, automatic, agiso::ddop::BOOM_ELEMENT, 1);
		check(rig.run_until([&]() { return "0000" == hal.open(); }, 1000) >= 0, "automatic: nothing works until the TC says so");
		rig.tc->send_set_value(rig.tc->client, setSections, agiso::ddop::BOOM_ELEMENT, 0xFFFFFF05); // 1, 2 on, 3, 4 off
		check(rig.run_until([&]() { return "1100" == hal.open(); }, 1000) >= 0, "the TC switches the sections");
		rig.runtime.select_section(0, false);
		check(rig.run_until([&]() { return "0100" == hal.open(); }, 1000) >= 0, "the operator can still switch one off");
		rig.tc->values.clear();
		rig.tc->send_request_value(rig.tc->client, actualSections, agiso::ddop::BOOM_ELEMENT);
		// The previous state can still be on its way, the last one counts
		rig.run_until([&]() { return static_cast<std::int32_t>(0xFFFFFF04) == rig.tc->values[{ agiso::ddop::BOOM_ELEMENT, actualSections }]; }, 2000);
		check(static_cast<std::int32_t>(0xFFFFFF04) == rig.tc->values[{ agiso::ddop::BOOM_ELEMENT, actualSections }], "the TC sees what really works");

		rig.tcAlive = false;
		check(rig.run_until([&]() { return !rig.runtime.get_tc()->get_is_connected(); }, 9000) >= 0, "notices that the TC is gone");
		rig.run(100);
		check(rig.runtime.get_operating() && ("0100" == hal.open()), "goes on without it, and no section opens by itself");
		rig.runtime.select_section(3, true);
		rig.run(50);
		check("0101" == hal.open(), "the operator has the sections again");
		rig.tcAlive = true;
		check(rig.run_until([&]() { return rig.runtime.get_tc()->get_is_connected(); }, 20000) >= 0, "the TC is back");
		check("0101" == hal.open(), "and changes nothing by itself");
	}

	std::string label(std::vector<std::uint8_t> description)
	{
		DeviceDescriptorObjectPool pool;
		pool.deserialize_binary_object_pool(description, NAME(0));
		auto device = std::dynamic_pointer_cast<task_controller_object::DeviceObject>(pool.get_object_by_index(0));
		return device ? device->get_structure_label() : "";
	}

	void test_tc_geometry()
	{
		TaskRig task;
		Rig &rig = task.rig;
		if (nullptr == rig.tc->client)
		{
			return;
		}
		const auto oldDescription = rig.tc->ddop;
		rig.runtime.request_operation(false);
		rig.tc->client.reset();
		task.machine.boomX_mm = -1600;
		check(rig.runtime.geometry_changed(), "takes a new geometry");
		check(rig.run_until([&]() { return nullptr != rig.tc->client; }, 20000) >= 0, "and sends the description to the TC again");
		check(rig.tc->poolGood && (oldDescription != rig.tc->ddop), "it is another description");
		const std::string oldLabel = label(oldDescription), newLabel = label(rig.tc->ddop);
		check((7 == newLabel.size()) && (oldLabel != newLabel), "with another structure label: " + oldLabel + " -> " + newLabel);
	}

	void test_distance()
	{
		TestImplement implement;
		Rig rig(implement);
		rig.add_tractor(3.6f);
		auto &wheel = rig.tractor->wheelBasedSpeedTransmitData;
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return implement.last.speed_kmh.has_value(); }, 5000) >= 0, "sees the speed");
		check(agiso::SpeedSource::Wheel == implement.last.speedSource, "knows that it is the wheel speed");
		check(agiso::Direction::Forward == implement.last.direction, "and forward");

		auto drive_to = [&](std::uint32_t distance_mm) {
			wheel.set_machine_distance(distance_mm);
			rig.run(350);
		};
		implement.distance_m = 0;
		drive_to(1500);
		drive_to(4000);
		check(std::abs(implement.distance_m - 4.0) < 0.0001, "counts the 4 m of the tractor exactly");
		drive_to(500);
		check(std::abs(implement.distance_m - 4.0) < 0.0001, "a restarted counter is no distance");
		drive_to(0xFAFFFFFF - 999); // a jump of 4000 km
		check(std::abs(implement.distance_m - 4.0) < 0.0001, "nor is a jump");
		drive_to(1000); // 999 mm to the last value, one to 0, and 1000 more
		check(std::abs(implement.distance_m - 6.0) < 0.0001, "goes on over the overflow of the counter");
		wheel.set_machine_direction_of_travel(MachineDirection::Reverse);
		drive_to(2000);
		check((agiso::Direction::Reverse == implement.last.direction) && (std::abs(implement.distance_m - 7.0) < 0.0001), "in reverse it counts too, and says so");

		// The stack sends 0 for a value that is not available, so these are sent by hand: speed, distance, 0xFF, direction
		rig.tractor.reset();
		auto run_raw = [&](std::uint8_t speedLow, std::uint8_t speedHigh, int ms) {
			for (int i = 0; i < ms / 100; i++)
			{
				rig.send(rig.tractorEcu, 0xFE48, { speedLow, speedHigh, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, true);
				rig.run(100);
			}
		};
		run_raw(0xE8, 0x03, 400); // 1000 mm/s
		check(agiso::Direction::Unknown == implement.last.direction, "no direction is not forward");
		implement.distance_m = implement.time_s = 0;
		run_raw(0xE8, 0x03, 1000);
		const double expected = implement.time_s; // at 1 m/s
		check(std::abs(implement.distance_m - expected) < 0.05, "without a counter it comes from the speed: " + std::to_string(implement.distance_m) + " of " + std::to_string(expected));

		bool always = true;
		for (int i = 0; i < 5; i++)
		{
			// 2 Hz, and the third one is lost
			if (2 != i)
			{
				run_raw(0xE8, 0x03, 100);
			}
			always = always && (rig.run_until([&]() { return !implement.last.speed_kmh.has_value(); }, (2 != i) ? 400 : 500) < 0);
		}
		check(always, "2 messages per second are enough, even if one is lost");
		rig.run(1300);
		check(!implement.last.speed_kmh.has_value(), "a longer one is no speed");
		run_raw(0xE8, 0x03, 200);
		run_raw(0xFF, 0xFF, 400);
		check(!implement.last.speed_kmh.has_value() && !implement.last.speeds.wheel, "a tractor that does not know its speed is not a standing one");
		run_raw(0xFF, 0xFF, 2500);
		check(rig.runtime.get_reason_active(SafeReason::TractorLost), "but the loss of the speed");
		run_raw(0xE8, 0x03, 200);

		implement.ownSpeed = agiso::Speed{ agiso::SpeedSource::Own, 7.2f, agiso::Direction::Reverse, 0.25 };
		rig.run(20);
		check((agiso::SpeedSource::Own == implement.last.speedSource) && (7.2f == implement.last.speed_kmh) && (0.25 == implement.last.distance_m), "the machine can use its own sensor");
		check(implement.last.speeds.wheel.has_value(), "and still sees the tractor");
		implement.ownSpeed->kmh = std::nanf("");
		rig.run(20);
		check((agiso::SpeedSource::Wheel == implement.last.speedSource) && (3.6f == implement.last.speed_kmh), "a broken sensor leaves it to the next one in the order");
		implement.order = { agiso::SpeedSource::Own };
		rig.run(20);
		check(!implement.last.speed_kmh.has_value() && (agiso::SpeedSource::None == implement.last.speedSource) && (0 == implement.last.distance_m), "one that is not in the order is not used");
		implement.ownSpeed->kmh = 7.2f;
		implement.order = { agiso::SpeedSource::Wheel, agiso::SpeedSource::Own };
		rig.run(20);
		check(agiso::SpeedSource::Wheel == implement.last.speedSource, "the order can change while it runs");
		rig.run(1400);
		check(agiso::SpeedSource::Own == implement.last.speedSource, "without the first one the second takes over");
		run_raw(0xE8, 0x03, 200);
		check(agiso::SpeedSource::Wheel == implement.last.speedSource, "until the first one is back");
	}

	void test_simulation()
	{
		TestImplement implement;
		implement.shape.sections = { { 3000 } };
		Rig rig(implement);
		check(rig.runtime.start(0), "starts");
		check(!rig.runtime.simulate_speed(-1.0f) && !rig.runtime.simulate_speed(51.0f) && !rig.runtime.simulate_speed(std::nanf("")), "refuses a speed that makes no sense");
		check(rig.runtime.simulate_speed(36.0f), "can be switched on without a tractor");
		check(rig.run_until([&]() { return rig.runtime.request_operation(true); }, 5000) >= 0, "and START works");
		implement.distance_m = implement.time_s = 0;
		rig.run(1000);
		check((36.0f == implement.last.speed_kmh) && (agiso::SpeedSource::Simulated == implement.last.speedSource) && implement.last.sections[0], "the machine works at that speed");
		check((implement.time_s > 0.9) && (std::abs(implement.distance_m - 10.0 * implement.time_s) < 0.01), "and distance");
		check(0 == rig.runtime.get_area(), "but it is not counted as work");

		rig.add_tractor(0.0f);
		check(rig.run_until([&]() { return implement.last.speeds.wheel.has_value(); }, 5000) >= 0, "a standing tractor comes to the bus");
		check((36.0f == implement.last.speed_kmh) && implement.last.operating, "the simulated speed stays");
		check(rig.runtime.simulate_speed(18.0f), "it can be changed while working");
		rig.run(20);
		check(18.0f == implement.last.speed_kmh, "at once");

		rig.tractor->wheelBasedSpeedTransmitData.set_machine_speed(1000); // 3.6 km/h
		check(rig.run_until([&]() { return !implement.last.operating; }, 1000) >= 0, "when the tractor moves the machine stops");
		check(!rig.runtime.get_simulated_speed().has_value() && (agiso::SpeedSource::Wheel == implement.last.speedSource), "and the real speed is back");
		check(!rig.runtime.simulate_speed(10.0f), "it can't be switched on while moving");
		check(rig.runtime.request_operation(true), "normal work can start");
		rig.tractor->wheelBasedSpeedTransmitData.set_machine_speed(0);
		rig.run(500);
		check(!rig.runtime.simulate_speed(10.0f), "nor in the middle of the work");
		rig.runtime.request_operation(false);
		check(rig.runtime.simulate_speed(10.0f) && rig.runtime.simulate_speed(std::nullopt), "on and off");
		rig.run(20);
		check(agiso::SpeedSource::Wheel == implement.last.speedSource, "off is off");
	}

	void test_service()
	{
		using agiso::Service;
		TestImplement implement;
		implement.can.safeStateWithoutTractorSpeed = false;
		Rig rig(implement);
		rig.add_button();
		check(rig.runtime.start(0), "starts");
		check(!rig.runtime.hold_service(), "a held key alone starts nothing");
		check(rig.runtime.begin_service(Service::WhileHeld), "a pressed key does");
		check(rig.run_until([&]() { return implement.last.service; }, 100) >= 0, "the machine may move");
		check(!implement.last.operating, "but it does not operate");
		for (int i = 0; i < 5; i++)
		{
			rig.run(200);
			rig.runtime.hold_service();
		}
		check(implement.last.service, "goes on while the key is held");
		const long time = rig.run_until([&]() { return !implement.last.service; }, 1000);
		check((time >= 250) && (time <= 400), "ends 300 ms after the last sign of the key");
		check(!rig.runtime.hold_service(), "and does not come back with a held key");

		check(!rig.runtime.begin_service(Service::WhileScreenShown), "no movement without a screen to stop it");
		rig.runtime.begin_service(Service::WhileHeld);
		implement.ownSpeed = agiso::Speed{ agiso::SpeedSource::Own, 3.0f, agiso::Direction::Forward, std::nullopt };
		rig.run(20);
		check(!implement.last.service && !rig.runtime.begin_service(Service::WhileHeld), "not while the machine moves");
		implement.ownSpeed.reset();
		rig.run(20);

		check(rig.run_until([&]() { return !rig.runtime.get_reason_active(SafeReason::AddressLost); }, 5000) >= 0, "is on the bus");
		check(rig.runtime.begin_service(Service::WhileHeld), "starts again");
		rig.set_button(true);
		check(rig.run_until([&]() { rig.runtime.hold_service(); return !implement.last.service; }, 1000) >= 0, "the stop button ends it, even with a held key");
		check(!rig.runtime.begin_service(Service::WhileHeld), "and lets nothing start");
		rig.set_button(false);
		check(rig.run_until([&]() { return !rig.runtime.get_reason_active(SafeReason::StopAll); }, 2000) >= 0, "the button is released");
		rig.runtime.begin_service(Service::WhileHeld);
		check(rig.runtime.request_operation(true) && !rig.runtime.get_service(), "operating ends it");
		check(!rig.runtime.begin_service(Service::WhileHeld), "and does not let it start");
	}

	void test_screen()
	{
		using agiso::Service;
		TestImplement implement;
		implement.can.safeStateWithoutTractorSpeed = false;
		implement.can.virtualTerminal = true;
		Rig rig(implement);
		rig.add_vt();
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return implement.last.vtConnected; }, 20000) >= 0, "the VT takes the object pool");
		rig.vt->show(0x90);
		rig.run(1200);
		check(!implement.last.screenShown, "the VT shows another machine");
		check(!rig.runtime.begin_service(Service::WhileScreenShown), "so nothing may move");
		rig.vt->show(rig.runtime.get_control_function()->get_address());
		check(rig.run_until([&]() { return implement.last.screenShown; }, 2500) >= 0, "now it shows ours");
		check(rig.runtime.begin_service(Service::WhileScreenShown), "a calibration can start");
		rig.run(1500);
		check(implement.last.service, "and runs without a held key");
		rig.vt->show(0x90);
		check(rig.run_until([&]() { return !implement.last.service; }, 2500) >= 0, "it ends when the operator looks at another machine");
		check(!implement.last.screenShown, "because the screen is gone");

		check(rig.runtime.request_operation(true), "working does not need the screen");
		rig.run(50);
		const auto before = count(implement.reasons, SafeReason::ScreenError);
		// VT Change Active Mask, ISO 11783-6, H.14: mask 1000, an object is missing, object 6000
		rig.send(rig.vtEcu, 0xE600, { 0x06, 0xE8, 0x03, 0x04, 0x70, 0x17, 0xE8, 0x03 });
		check(rig.run_until([&]() { return !implement.last.operating; }, 500) >= 0, "an error in a mask stops the machine");
		check((0 == before) && (1 == count(implement.reasons, SafeReason::ScreenError)), "it enters the safe state once");
		check((1 == implement.screenErrors.size()) && (1000 == implement.screenErrors[0].maskId) && (6000 == implement.screenErrors[0].objectId) && !implement.screenErrors[0].poolDeleted, "and says which object it was");
		rig.run(100);
		check(!implement.last.operating && rig.runtime.request_operation(true), "only the operator starts it again");
	}

	std::shared_ptr<task_controller_object::Object> find_text(std::vector<std::uint8_t> description, const std::string &text)
	{
		DeviceDescriptorObjectPool pool;
		pool.deserialize_binary_object_pool(description, NAME(0));
		for (std::uint16_t i = 0; i < pool.size(); i++)
		{
			if (text == pool.get_object_by_index(i)->get_designator())
			{
				return pool.get_object_by_index(i);
			}
		}
		return nullptr;
	}

	void test_languages()
	{
		TestImplement implement;
		implement.can.safeStateWithoutTractorSpeed = false;
		implement.can.virtualTerminal = true;
		implement.can.taskController = true;
		implement.shape.sections = { { 3000 } };
		implement.spoken = { "en", "hu", "de" };
		Rig rig(implement);
		rig.add_vt();
		rig.add_tc();
		check(rig.runtime.start(0), "starts with three languages");
		check(rig.run_until([&]() { return implement.last.vtConnected; }, 20000) >= 0, "a VT that does not tell its language gets a pool");
		check(("en" == rig.runtime.get_language()) && ("T-en   " == rig.vt->savedVersion), "it is the first language: " + rig.vt->savedVersion);

		rig.runtime.request_operation(true);
		rig.vt->set_language("hu");
		rig.run(1000);
		check(("en" == rig.runtime.get_language()) && implement.last.operating, "a new language does not take the screen from a working machine");
		rig.runtime.request_operation(false);
		check(rig.run_until([&]() { return "T-hu   " == rig.vt->savedVersion; }, 20000) >= 0, "it comes when the machine stops");
		check(rig.run_until([&]() { return implement.last.vtConnected; }, 20000) >= 0, "the VT is connected again");
		check(rig.run_until([&]() { return nullptr != find_text(rig.tc->ddop, "Keret"); }, 30000) >= 0, "the TC gets the translated description");

		rig.vt->set_language("fr");
		check(rig.run_until([&]() { return "en" == rig.runtime.get_language(); }, 3000) >= 0, "an unknown language gives the first one");
		check(!rig.runtime.set_language("fr") && rig.runtime.set_language("de"), "the operator can choose one that is there");
		rig.run(50);
		check("de" == rig.runtime.get_language(), "whatever the VT speaks");
		rig.runtime.set_language("");
		rig.run(50);
		check("en" == rig.runtime.get_language(), "or follow the VT again");
	}

	std::string hex(const std::string &bytes)
	{
		std::ostringstream text;
		for (char byte : bytes)
		{
			text << std::hex << static_cast<int>(static_cast<std::uint8_t>(byte)) << ' ';
		}
		return text.str();
	}

	void test_auxiliary()
	{
		TestImplement implement;
		implement.can.safeStateWithoutTractorSpeed = false;
		implement.can.virtualTerminal = true;
		implement.can.auxFunctions = { agiso::AuxType::BooleanLatching, agiso::AuxType::BooleanMomentary };
		Rig rig(implement);
		rig.add_vt();
		auto joystick = Rig::claim(NAME::Function::AuxiliaryValveControl, 0xC0);
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return implement.last.vtConnected; }, 20000) >= 0, "the VT takes the object pool");

		// Our function 7000 of type 0, a switch, on input 100 of the joystick
		constexpr std::uint16_t FUNCTION = 7000;
		bool alive = true;
		auto lastMaintenance = Clock::now();
		auto run = [&](const std::function<bool()> &done, int ms) {
			return rig.run_until([&]() {
				if (alive && (Clock::now() - lastMaintenance >= std::chrono::milliseconds(100)))
				{
					lastMaintenance = Clock::now();
					rig.send(joystick, 0xE700, { 0x23, 0x34, 0x12, 1, 0xFF, 0xFF, 0xFF, 0xFF }, true); // J.7.2, ready
				}
				return done();
			}, ms);
		};
		auto wait = [&](int ms) { run([]() { return false; }, ms); };
		auto status = [&](std::uint8_t value, std::uint8_t switchedOn) {
			const int before = implement.auxEvents;
			rig.send(joystick, 0xE600, { 0x26, 100, 0, value, 0, switchedOn, 0, 0 }, true); // J.7.9
			return run([&]() { return implement.auxEvents > before; }, 500) >= 0;
		};
		wait(500);
		std::vector<std::uint8_t> assign = { 0x24 }; // J.7.5
		for (int i = 0; i < 8; i++)
		{
			assign.push_back(static_cast<std::uint8_t>(joystick->get_NAME().get_full_name() >> (8 * i)));
		}
		for (std::uint8_t byte : { 0x00, 100, 0, FUNCTION & 0xFF, FUNCTION >> 8, 0xFF, 0xFF })
		{
			assign.push_back(byte);
		}
		rig.send(rig.vtEcu, 0xE600, assign);
		check(run([&]() { return !implement.savedAux.empty(); }, 3000) >= 0, "the operator assigns an input, and it is saved");
		check(!implement.savedAux.empty() && (0x1234 == implement.savedAux[0].model) && (1 == implement.savedAux[0].assignments.size()) && (FUNCTION == implement.savedAux[0].assignments[0].functionId) && (100 == implement.savedAux[0].assignments[0].inputId), "with everything that is needed");

		check(status(1, 5), "the state of the switch arrives");
		check((FUNCTION == implement.lastAux.functionId) && (1 == implement.lastAux.value1) && (0 == implement.activations), "a switch that was on already was not pressed now");
		check(status(1, 5) && (0 == implement.activations), "nor when it repeats that");
		check(status(0, 5) && status(1, 6) && (1 == implement.activations), "switching it off and on is one activation");
		check(status(1, 6) && (1 == implement.activations), "and only one");
		check(status(1, 7) && (2 == implement.activations), "a lost message does not lose the activation");
		check(status(1, 1) && (2 == implement.activations), "a joystick that restarted activates nothing");
		wait(1700);
		check(status(1, 2) && (2 == implement.activations), "nor what happened in a gap");

		Replies replies({ 0xFC8E });
		ParameterGroupNumberRequestProtocol::request_parameter_group_number(0xFC8E, rig.tool, rig.remote_implement());
		check(run([&]() { return replies.has(0xFC8E); }, 2500) >= 0, "functionalities");
		// AUX-N functions: number 6, generation 1, one option byte: types 0 and 2
		check(replies.text(0xFC8E).find(std::string("\x06\x01\x01\x05", 4)) != std::string::npos, "they list the types of the auxiliary functions: " + hex(replies.text(0xFC8E)));
	}

	void test_documentation()
	{
		TestImplement implement;
		implement.can.documentationOnly = true;
		implement.can.safeStateWithoutTractorSpeed = false;
		implement.shape.sections = { { 3000 } };
		implement.shape.workSwitch = true;
		implement.lowered = false;
		Rig rig(implement);
		rig.add_tractor(36.0f);
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return implement.last.speed_kmh.has_value(); }, 5000) >= 0, "sees the speed");
		check(!implement.last.sections[0], "a lifted machine does not work");
		implement.lowered = true;
		rig.run(1000);
		check(implement.last.sections[0] && (rig.runtime.get_area() > 20), "a lowered one is documented, nobody has to switch it on");
		check(!implement.last.operating && !rig.runtime.request_operation(true), "and it never gets the permission to move something");
		check(!rig.runtime.begin_service(agiso::Service::WhileHeld), "not even for service");
	}

	void test_ground_drive()
	{
		using Sections = std::vector<bool>;
		TestImplement implement;
		implement.can.groundDrive = true;
		implement.can.safeStateWithoutTractorSpeed = false;
		implement.shape.sections = { { 1500 }, { 1500 } };
		implement.shape.sectionControl = true;
		implement.shape.workSwitch = true;
		implement.lowered = true;
		Rig rig(implement);
		rig.add_button();
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return !rig.runtime.get_reason_active(SafeReason::AddressLost); }, 5000) >= 0, "is on the bus");
		rig.run(700);
		check(!implement.last.operating, "a machine that was down at the start does not begin by itself");
		auto lift_and_lower = [&](int ms) {
			implement.lowered = false;
			rig.run(ms);
			implement.lowered = true;
			rig.run(50);
		};
		lift_and_lower(100);
		check(!implement.last.operating, "nor with a bouncing work switch");
		lift_and_lower(700);
		check(implement.last.operating && (Sections({ true, true }) == implement.last.sections), "lowering it starts the work, without a START key");
		rig.runtime.select_section(1, false);
		rig.run(20);
		check(Sections({ true, false }) == implement.last.sections, "the sections and clutches can be switched");
		implement.lowered = false;
		rig.run(700);
		check(Sections({ false, false }) == implement.last.sections, "lifting it switches them off");
		implement.lowered = true;
		rig.run(50);
		check(Sections({ true, false }) == implement.last.sections, "and lowering on again");

		rig.set_button(true);
		check(rig.run_until([&]() { return !implement.last.operating; }, 2000) >= 0, "the stop button stops it");
		check(Sections({ false, false }) == implement.last.sections, "with all sections off");
		lift_and_lower(700);
		check(!implement.last.operating, "lowering does not start it while the button is pressed");
		rig.set_button(false);
		rig.run(700);
		check(!rig.runtime.get_reason_active(SafeReason::StopAll) && !implement.last.operating, "nor does releasing the button");
		lift_and_lower(700);
		check(implement.last.operating, "but the next lowering does");
	}

	std::vector<std::uint8_t> packet(std::uint8_t number, std::uint8_t byte5, std::uint8_t byte6, std::uint8_t byte11, std::uint8_t byte12)
	{
		std::vector<std::uint8_t> data = { 0x80, 0x81, 0x7F, number, 8, byte5, byte6, 0, 0, 0, 0, byte11, byte12, 0 };
		for (std::size_t i = 2; i < 13; i++)
		{
			data[13] = static_cast<std::uint8_t>(data[13] + data[i]);
		}
		return data;
	}

	void test_agopengps()
	{
		agiso::AgOpenGps aog;
		const auto speed = packet(254, 85, 0, 0, 0); // 8.5 km/h
		auto sections = packet(239, 0, 85, 0x05, 0x01); // 1, 3 and 9
		check(aog.on_packet(speed.data(), speed.size(), 1000) && !aog.get_speed(1000).has_value(), "it is off until somebody switches it on");
		aog.set_enabled(true);
		check(!aog.get_speed(1000).has_value(), "and starts with nothing");
		check(aog.on_packet(speed.data(), speed.size(), 1000) && aog.on_packet(sections.data(), sections.size(), 1000), "takes the packets");
		check(aog.get_speed(1100).has_value() && (std::abs(aog.get_speed(1100)->kmh - 8.5f) < 0.001f), "with the speed");
		const auto nine = aog.get_sections(9, 1100);
		check(nine.has_value() && (std::vector<bool>({ true, false, true, false, false, false, false, false, true }) == nine.value()), "and the sections");
		check(!aog.get_sections(17, 1100).has_value(), "not more sections than there are");
		check(!aog.get_speed(2501).has_value() && !aog.get_sections(9, 2501).has_value(), "forgets them after 1.5 s");
		sections[11] = 0xFF;
		check(!aog.on_packet(sections.data(), sections.size(), 3000), "a wrong checksum is refused");
		check(!aog.on_packet(speed.data(), 13, 3000) && !aog.on_packet(nullptr, 0, 3000), "a short packet too");
		aog.on_packet(speed.data(), speed.size(), 3000);
		aog.set_enabled(false);
		check(!aog.get_speed(3000).has_value(), "and it can be switched off");

		// The sections of something else than the TC
		using Sections = std::vector<bool>;
		using agiso::SectionSource;
		TestImplement implement;
		implement.can.safeStateWithoutTractorSpeed = false;
		implement.shape.sections = { { 1000 }, { 1000 }, { 1000 } };
		implement.shape.sectionControl = true;
		Rig rig(implement);
		check(rig.runtime.start(0), "starts");
		check(rig.run_until([&]() { return rig.runtime.request_operation(true); }, 5000) >= 0, "can be switched on");
		check(!rig.runtime.request_automatic_sections(true, SectionSource::External), "not automatic without a source");
		implement.external = Sections({ true, false, true });
		check(rig.runtime.request_automatic_sections(true, SectionSource::External), "with one it is");
		rig.run(20);
		check((Sections({ true, false, true }) == implement.last.sections) && (SectionSource::External == implement.last.sectionSource), "and it switches the sections");
		check(!rig.runtime.request_automatic_sections(true), "the TC can't take over by itself");
		implement.external.reset();
		rig.run(20);
		check((Sections({ true, false, true }) == implement.last.sections) && (SectionSource::Operator == implement.last.sectionSource), "without the source no section opens by itself");
		implement.external = Sections({ true, true, true });
		rig.run(20);
		check(Sections({ true, false, true }) == implement.last.sections, "nor when it is back");
	}

	void test_description()
	{
		TestImplement implement;
		implement.shape.connector = agiso::Connector::HitchHook;
		implement.shape.pivotX_mm = 2500;
		implement.shape.sections = { { 3000 } };
		std::vector<std::uint8_t> data;
		auto description = agiso::build_device_description(implement, NAME(0), "hu");
		check((nullptr != description) && description->generate_binary_object_pool(data), "makes a description");
		auto value = [&](const char *text) {
			const auto property = std::dynamic_pointer_cast<task_controller_object::DevicePropertyObject>(find_text(data, text));
			return property ? property->get_value() : -1;
		};
		check(4 == value("Type"), "with a hitch hook");
		check(2500 == value("Pivot X"), "and the pivot of a steering drawbar");
		check((nullptr != find_text(data, "Keret")) && (nullptr == find_text(data, "Boom")), "in the language of the operator");
		check(!agiso::ddop::add_child(*description, 60000, agiso::ddop::BOOM_OBJECT) && !agiso::ddop::add_child(*description, 10, agiso::ddop::BOOM_OBJECT), "only a device element can have children");
	}
}

int main(int argc, char **argv)
{
	const std::map<std::string, void (*)()> tests = {
		{ "contract", test_contract },
		{ "diagnostics", test_diagnostics },
		{ "faults", test_faults },
		{ "vt_loss", test_vt_loss },
		{ "stop_button", test_stop_button },
		{ "tractor_loss", test_tractor_loss },
		{ "sections", test_sections },
		{ "tc_values", test_tc_values },
		{ "tc_sections", test_tc_sections },
		{ "tc_geometry", test_tc_geometry },
		{ "distance", test_distance },
		{ "simulation", test_simulation },
		{ "service", test_service },
		{ "screen", test_screen },
		{ "languages", test_languages },
		{ "auxiliary", test_auxiliary },
		{ "documentation", test_documentation },
		{ "ground_drive", test_ground_drive },
		{ "agopengps", test_agopengps },
		{ "description", test_description },
	};
	const auto test = tests.find(argc > 1 ? argv[1] : "");
	if (tests.end() == test)
	{
		std::cout << "ImplementTests <test>, one of:";
		for (const auto &t : tests)
		{
			std::cout << " " << t.first;
		}
		std::cout << std::endl;
		return 2;
	}
	test->second();
	std::cout << (0 == failures ? "PASSED" : "FAILED") << std::endl;
	return 0 == failures ? 0 : 1;
}
