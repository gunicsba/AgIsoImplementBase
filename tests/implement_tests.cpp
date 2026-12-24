// Runs an implement on a virtual bus, against the VT server and TC server of AgIsoStack++, a tractor, a stop
// button and a diagnostic tool. Port 0 is the implement, port 1 all the others.
//   ImplementTests <test>
#include "agiso_implement/implement_runtime.hpp"
#include "machine.hpp"
#include "pool.hpp"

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
		void tick(const agiso::Inputs &in) override { last = in; }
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
		bool save_version(const std::vector<std::uint8_t> &, const std::vector<std::uint8_t> &, NAME) override { return true; }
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
			vt = std::make_unique<TestVt>(claim(NAME::Function::VirtualTerminal, 0x26));
			vt->initialize();
		}
		void add_tc()
		{
			tc = std::make_unique<TestTc>(claim(NAME::Function::TaskController, 0xF7));
			tc->initialize();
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
			{ "object pool for the VT", [](TestImplement &i) { i.can.virtualTerminal = true; } },
			{ "geometry for the TC", [](TestImplement &i) { i.can.taskController = true; } },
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
		check((time >= 0) && (time < 300), "stops at once with the button");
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
