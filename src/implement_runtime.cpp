//================================================================================================
/// @file implement_runtime.cpp
///
/// @brief Runs an Implement on the ISOBUS and does what every implement has to do.
//================================================================================================
#include "agiso_implement/implement_runtime.hpp"

#include "device_description.hpp"

#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isobus/utility/system_timing.hpp"

#include <algorithm>

using namespace isobus;

namespace agiso
{
	namespace
	{
		constexpr std::size_t MAX_QUEUED_EVENTS = 64;
		constexpr std::size_t MAX_SECTIONS = 255; // the TC client reports the number in one byte
		constexpr std::size_t SECTIONS_PER_GROUP = 16; // in one condensed work state, two bits each
		constexpr std::uint16_t ACTUAL_SECTIONS = static_cast<std::uint16_t>(DataDescriptionIndex::ActualCondensedWorkState1_16);
		constexpr std::uint16_t SETPOINT_SECTIONS = static_cast<std::uint16_t>(DataDescriptionIndex::SetpointCondensedWorkState1_16);
		constexpr std::uint32_t MAX_VALID_SPEED = 0xFAFF; // above it: error or not available
		constexpr float MM_PER_S_TO_KMH = 0.0036f;
		constexpr std::uint32_t TRACTOR_TIMEOUT_MS = 1500; // the speed comes every 100 ms, a few lost ones must not stop the machine

		std::uint16_t number(DataDescriptionIndex ddi)
		{
			return static_cast<std::uint16_t>(ddi);
		}

		std::uint32_t bit(SafeReason reason)
		{
			return 1U << static_cast<std::uint8_t>(reason);
		}

		NAME make_name(const Identity &identity)
		{
			NAME name(0);
			name.set_arbitrary_address_capable(true); // ISO 11783-5, 4.2: required
			name.set_industry_group(static_cast<std::uint8_t>(NAME::IndustryGroup::AgriculturalAndForestryEquipment));
			name.set_device_class(identity.deviceClass.value());
			name.set_device_class_instance(identity.deviceClassInstance);
			name.set_function_code(identity.functionCode.value());
			name.set_function_instance(identity.functionInstance);
			name.set_ecu_instance(identity.ecuInstance);
			name.set_manufacturer_code(identity.manufacturerCode.value());
			name.set_identity_number(identity.identityNumber.value());
			return name;
		}
	}

	ImplementRuntime::ImplementRuntime(Implement &implementToRun) :
	  implement(implementToRun)
	{
	}

	ImplementRuntime::~ImplementRuntime()
	{
		stop();
	}

	std::vector<std::string> ImplementRuntime::check(const Implement &implement)
	{
		std::vector<std::string> missing;
		auto require = [&missing](bool ok, const char *what) {
			if (!ok)
			{
				missing.emplace_back(what);
			}
		};
		const Identity identity = implement.identity();
		require(identity.manufacturerCode.has_value() && identity.manufacturerCode.value() < 2048, "Identity::manufacturerCode, 11 bits");
		require(identity.identityNumber.has_value() && identity.identityNumber.value() < (1U << 21), "Identity::identityNumber, 21 bits");
		require(identity.deviceClass.has_value() && identity.deviceClass.value() < 128, "Identity::deviceClass, 7 bits");
		require(identity.functionCode.has_value(), "Identity::functionCode");
		require(identity.deviceClassInstance < 16, "Identity::deviceClassInstance, 4 bits");
		require(identity.functionInstance < 32, "Identity::functionInstance, 5 bits");
		require(identity.ecuInstance < 8, "Identity::ecuInstance, 3 bits");
		require(!identity.partNumber.empty(), "Identity::partNumber");
		require(!identity.serialNumber.empty(), "Identity::serialNumber");
		require(!identity.manufacturerName.empty(), "Identity::manufacturerName");
		require(!identity.hardwareId.empty(), "Identity::hardwareId");
		require(!identity.softwareVersion.empty(), "Identity::softwareVersion");
		require(!identity.productCode.empty(), "Identity::productCode");
		require(!identity.productBrand.empty(), "Identity::productBrand");
		require(!identity.productModel.empty(), "Identity::productModel");

		const Capabilities capabilities = implement.capabilities();
		if (capabilities.virtualTerminal)
		{
			const ObjectPool pool = implement.object_pool();
			require((nullptr != pool.data) && (0 != pool.size), "object_pool(), because of Capabilities::virtualTerminal");
			require(!pool.version.empty() && (pool.version.size() <= 7), "ObjectPool::version, 1 to 7 characters");
		}
		for (const auto &error : check_geometry(implement.geometry(), capabilities))
		{
			missing.push_back(error);
		}
		return missing;
	}

	std::vector<std::string> ImplementRuntime::check_geometry(const Geometry &geometry, const Capabilities &capabilities)
	{
		std::vector<std::string> missing;
		if (geometry.sections.empty() && (capabilities.taskController || geometry.sectionControl))
		{
			missing.emplace_back("Geometry::sections, at least one");
		}
		if (geometry.sections.size() > MAX_SECTIONS)
		{
			missing.emplace_back("Geometry::sections, at most 255");
		}
		for (const Section &section : geometry.sections)
		{
			if (section.width_mm <= 0)
			{
				missing.emplace_back("Section::width_mm");
				break;
			}
		}
		return missing;
	}

	bool ImplementRuntime::start(std::uint8_t canPort)
	{
		if (started)
		{
			return true;
		}
		errors = check(implement);
		if (errors.empty())
		{
			const Identity identity = implement.identity();
			capabilities = implement.capabilities();
			implement.enter_safe_state(SafeReason::Startup);

			// Nothing of these is there yet, so the machine can't be started before they are
			activeReasons = bit(SafeReason::AddressLost);
			activeReasons |= capabilities.virtualTerminal ? bit(SafeReason::VtLost) : 0;
			activeReasons |= capabilities.safeStateWithoutTractorSpeed ? bit(SafeReason::TractorLost) : 0;
			set_geometry(implement.geometry());
			operating = false;
			restartTc = false;
			vtConnected = false;
			speedSeen = false;
			claimedAddress = NULL_CAN_ADDRESS;

			ecu = CANNetworkManager::CANNetwork.create_internal_control_function(make_name(identity), canPort, identity.preferredAddress.value_or(NULL_CAN_ADDRESS));
			started = true; // from here on stop() has something to clean up

			if (start_diagnostics(identity))
			{
				stopButton = std::make_unique<ShortcutButtonInterface>(ecu);
				stopButton->initialize();
				// Not only get_state(): a short press can be over when update() looks at it
				stopButton->get_stop_all_implement_operations_state_event_dispatcher().add_listener([this](ShortcutButtonInterface::StopAllImplementOperationsState state) {
					set_reason(SafeReason::StopAll, ShortcutButtonInterface::StopAllImplementOperationsState::StopImplementOperations == state);
				});
				speedMessages = std::make_unique<SpeedMessagesInterface>(nullptr); // listen only
				speedMessages->initialize();

				if (capabilities.virtualTerminal || capabilities.taskController)
				{
					// The TC client also wants to know the VT, for the language
					vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(canPort, { NAMEFilter(NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(NAME::Function::VirtualTerminal)) });
				}
				if (capabilities.virtualTerminal)
				{
					start_vt();
				}
				if (capabilities.taskController)
				{
					// ISO 11783-10, 6.7.1: normally the TC with function instance 0
					tcPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(canPort, { NAMEFilter(NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(NAME::Function::TaskController)), NAMEFilter(NAME::NAMEParameters::FunctionInstance, 0) });
					if (!start_tc())
					{
						errors.emplace_back("extend_ddop() failed");
					}
				}
			}
		}
		for (const auto &error : errors)
		{
			LOG_ERROR("[Implement]: Can't start, check: " + error);
		}
		if (!errors.empty())
		{
			stop();
			return false;
		}
		lastUpdate_ms = SystemTiming::get_timestamp_ms();
		implement.on_start(*this);
		return true;
	}

	bool ImplementRuntime::start_diagnostics(const Identity &identity)
	{
		using Field = DiagnosticProtocol::ECUIdentificationFields;

		diagnostics = std::make_unique<DiagnosticProtocol>(ecu);
		diagnostics->initialize();

		auto require = [this](bool ok, const char *what) {
			if (!ok)
			{
				errors.emplace_back(std::string(what) + ": too long, or has a '*' in it");
			}
		};
		require(diagnostics->set_ecu_id_field(Field::PartNumber, identity.partNumber), "Identity::partNumber");
		require(diagnostics->set_ecu_id_field(Field::SerialNumber, identity.serialNumber), "Identity::serialNumber");
		require(diagnostics->set_ecu_id_field(Field::Location, identity.location), "Identity::location");
		require(diagnostics->set_ecu_id_field(Field::Type, identity.type), "Identity::type");
		require(diagnostics->set_ecu_id_field(Field::ManufacturerName, identity.manufacturerName), "Identity::manufacturerName");
		require(diagnostics->set_ecu_id_field(Field::HardwareID, identity.hardwareId), "Identity::hardwareId");
		require(diagnostics->set_software_id_field(0, identity.softwareVersion), "Identity::softwareVersion");
		require(diagnostics->set_product_identification_code(identity.productCode), "Identity::productCode");
		require(diagnostics->set_product_identification_brand(identity.productBrand), "Identity::productBrand");
		require(diagnostics->set_product_identification_model(identity.productModel), "Identity::productModel");
		if (identity.certification.has_value())
		{
			const Certification &c = identity.certification.value();
			if (!diagnostics->set_compliance_certification(c.year, c.revision, c.laboratoryType, c.laboratoryId, c.referenceNumber))
			{
				errors.emplace_back("Identity::certification: a value is out of range");
			}
		}

		set_functionalities();
		return errors.empty();
	}

	void ImplementRuntime::set_functionalities()
	{
		using Functionality = ControlFunctionFunctionalities::Functionalities;
		// Generation 1 of each, as in the examples of the stack. To be checked against the AEF guidelines.
		auto &functionalities = diagnostics->ControlFunctionFunctionalitiesMessageInterface;
		functionalities.set_functionality_is_supported(Functionality::MinimumControlFunction, 1, true);
		functionalities.set_functionality_is_supported(Functionality::ShortcutButtonClient, 1, true);
		functionalities.set_functionality_is_supported(Functionality::UniversalTerminalWorkingSet, 1, capabilities.virtualTerminal);
		const bool geo = capabilities.taskController && (0 != capabilities.rateChannels);
		const bool sectionControl = capabilities.taskController && geometry.sectionControl;
		functionalities.set_functionality_is_supported(Functionality::TaskControllerBasicClient, 1, capabilities.taskController);
		functionalities.set_functionality_is_supported(Functionality::TaskControllerGeoClient, 1, geo);
		functionalities.set_functionality_is_supported(Functionality::TaskControllerSectionControlClient, 1, sectionControl);
		// The stack ignores the options of a functionality that is not there yet, so they come last
		if (geo)
		{
			functionalities.set_task_controller_geo_client_option(capabilities.rateChannels);
		}
		if (sectionControl)
		{
			functionalities.set_task_controller_section_control_client_option_state(1, static_cast<std::uint8_t>(geometry.sections.size()));
		}
	}

	void ImplementRuntime::set_geometry(const Geometry &value)
	{
		geometry = value;
		selectedSections.assign(geometry.sections.size(), true);
		tcSections.assign(geometry.sections.size(), false);
		workingSections.assign(geometry.sections.size(), false);
		automaticSections = false;
	}

	void ImplementRuntime::start_vt()
	{
		const ObjectPool pool = implement.object_pool();
		vt = std::make_shared<VirtualTerminalClient>(vtPartner, ecu);
		vt->set_object_pool(0, pool.data, pool.size, pool.version);
		vt->set_object_pool_scaling(0, pool.dataMaskSize, pool.softKeyHeight);
		vt->get_vt_soft_key_event_dispatcher().add_listener([this](const VirtualTerminalClient::VTKeyEvent &event) {
			queue_event({ VtEvent::Type::SoftKey, event.objectID, event.keyNumber, event.keyEvent, 0 });
		});
		vt->get_vt_button_event_dispatcher().add_listener([this](const VirtualTerminalClient::VTKeyEvent &event) {
			queue_event({ VtEvent::Type::Button, event.objectID, event.keyNumber, event.keyEvent, 0 });
		});
		vt->get_vt_change_numeric_value_event_dispatcher().add_listener([this](const VirtualTerminalClient::VTChangeNumericValueEvent &event) {
			queue_event({ VtEvent::Type::Number, event.objectID, 0, VtEvent::Action::ButtonUnlatchedOrReleased, event.value });
		});
		vt->initialize(false); // no thread, update() runs it
	}

	bool ImplementRuntime::start_tc()
	{
		auto description = build_device_description(implement, ecu->get_NAME());
		if (nullptr == description)
		{
			return false;
		}
		const auto sections = static_cast<std::uint8_t>(geometry.sectionControl ? geometry.sections.size() : 0);
		tc = std::make_shared<TaskControllerClient>(tcPartner, ecu, vtPartner);
		tc->configure(description, 1, sections, capabilities.rateChannels, true, false, 0 != capabilities.rateChannels, false, geometry.sectionControl);
		tc->add_request_value_callback(on_tc_read, this);
		tc->add_value_command_callback(on_tc_write, this);
		tc->initialize(false); // no thread, so the callbacks above run in update()
		return true;
	}

	void ImplementRuntime::stop()
	{
		if (!started)
		{
			return;
		}
		started = false;
		operating = false;
		implement.enter_safe_state(SafeReason::Shutdown); // first, whatever happens to the bus below

		if (nullptr != tc)
		{
			tc->terminate();
			tc.reset();
		}
		if (nullptr != vt)
		{
			vt->terminate();
			vt.reset();
		}
		speedMessages.reset();
		stopButton.reset();
		if (nullptr != diagnostics)
		{
			diagnostics->terminate();
			diagnostics.reset();
		}
		if (nullptr != vtPartner)
		{
			CANNetworkManager::CANNetwork.deactivate_control_function(vtPartner);
			vtPartner.reset();
		}
		if (nullptr != tcPartner)
		{
			CANNetworkManager::CANNetwork.deactivate_control_function(tcPartner);
			tcPartner.reset();
		}
		CANNetworkManager::CANNetwork.deactivate_control_function(ecu);
		ecu.reset();
		LOCK_GUARD(Mutex, eventsMutex);
		events.clear();
	}

	void ImplementRuntime::update()
	{
		if (!started)
		{
			return;
		}
		const std::uint32_t now_ms = SystemTiming::get_timestamp_ms();
		Inputs in;
		in.elapsed_s = static_cast<float>(now_ms - lastUpdate_ms) / 1000.0f;
		lastUpdate_ms = now_ms;

		// 1. What makes the machine stop comes before anything that could start or move it
		stopButton->update();
		speedMessages->update();
		in.speed_kmh = read_speed();
		if (in.speed_kmh.has_value())
		{
			lastSpeed_ms = now_ms;
			speedSeen = true;
		}
		if (nullptr != vt)
		{
			vt->update();
		}
		const bool vtWasConnected = vtConnected;
		vtConnected = (nullptr != vt) && vt->get_is_connected();
		if (vtWasConnected && !vtConnected)
		{
			// A key pressed just before the VT went away must not start the machine
			LOCK_GUARD(Mutex, eventsMutex);
			events.clear();
		}
		set_reason(SafeReason::AddressLost, !ecu->get_address_valid());
		set_reason(SafeReason::VtLost, capabilities.virtualTerminal && !vtConnected);
		set_reason(SafeReason::TractorLost, capabilities.safeStateWithoutTractorSpeed && (!speedSeen || (now_ms - lastSpeed_ms > TRACTOR_TIMEOUT_MS)));

		// 2. The rest of the bus
		diagnostics->update();
		if (ecu->get_address_valid() && (ecu->get_address() != claimedAddress))
		{
			claimedAddress = ecu->get_address();
			implement.on_address_claimed(claimedAddress);
		}
		if (restartTc)
		{
			// Not in geometry_changed(), which can be called from a callback of this client. The new client waits 6 s
			// before it reports to the TC, so the TC forgets the old one (ISO 11783-10, 6.6.2 and 6.6.3).
			restartTc = false;
			tc->terminate();
			if (!start_tc())
			{
				LOG_ERROR("[Implement]: extend_ddop() failed for the new geometry, no Task Controller.");
				tc.reset();
			}
		}
		if (nullptr != tc)
		{
			tc->update();
			in.tcConnected = tc->get_is_connected();
			in.tcTaskActive = tc->get_is_task_active();
		}

		// 3. The operator
		if (vtConnected && !vtWasConnected)
		{
			implement.on_vt_connected();
		}
		std::vector<VtEvent> newEvents;
		{
			LOCK_GUARD(Mutex, eventsMutex);
			newEvents.swap(events);
		}
		for (const auto &event : newEvents)
		{
			implement.on_vt_event(event);
		}

		// 4. The machine
		in.vtConnected = vtConnected;
		in.operating = operating;
		decide_sections(in);
		implement.tick(in);
	}

	void ImplementRuntime::decide_sections(Inputs &in)
	{
		if (automaticSections && !in.tcConnected)
		{
			// The operator goes on from what the TC did last, so no section opens by itself when the TC goes away
			for (std::size_t i = 0; i < selectedSections.size(); i++)
			{
				selectedSections[i] = selectedSections[i] && tcSections[i];
			}
			automaticSections = false;
		}
		in.inWorkPosition = !geometry.workSwitch || implement.read_work_switch();
		in.sectionsAutomatic = automaticSections;

		const std::vector<bool> before = workingSections;
		std::int32_t width_mm = 0;
		for (std::size_t i = 0; i < workingSections.size(); i++)
		{
			workingSections[i] = operating && in.inWorkPosition && selectedSections[i] && (!automaticSections || tcSections[i]);
			width_mm += workingSections[i] ? geometry.sections[i].width_mm : 0;
		}
		in.sections = workingSections;
		area_m2 += static_cast<double>(in.speed_kmh.value_or(0.0f)) / 3.6 * in.elapsed_s * width_mm / 1000.0;

		if (before != workingSections)
		{
			tc_value_changed(ddop::DEVICE_ELEMENT, number(DataDescriptionIndex::ActualWorkState));
			tc_value_changed(ddop::BOOM_ELEMENT, number(DataDescriptionIndex::ActualWorkingWidth));
			for (std::size_t group = 0; group * SECTIONS_PER_GROUP < workingSections.size(); group++)
			{
				tc_value_changed(ddop::BOOM_ELEMENT, static_cast<std::uint16_t>(ACTUAL_SECTIONS + group));
			}
		}
	}

	void ImplementRuntime::select_section(std::size_t index, bool on)
	{
		if (index < selectedSections.size())
		{
			selectedSections[index] = on;
		}
	}

	bool ImplementRuntime::get_section_selected(std::size_t index) const
	{
		return (index < selectedSections.size()) && selectedSections[index];
	}

	bool ImplementRuntime::request_automatic_sections(bool on)
	{
		const bool possible = geometry.sectionControl && (nullptr != tc) && tc->get_is_connected();
		if ((on != automaticSections) && (!on || possible))
		{
			automaticSections = on;
			// Nothing works until the TC says so
			tcSections.assign(tcSections.size(), false);
			tc_value_changed(ddop::BOOM_ELEMENT, number(DataDescriptionIndex::SectionControlState));
		}
		return on == automaticSections;
	}

	bool ImplementRuntime::geometry_changed()
	{
		const Geometry changed = implement.geometry();
		const auto problems = check_geometry(changed, capabilities);
		for (const auto &problem : problems)
		{
			LOG_ERROR("[Implement]: The new geometry is not valid, check: " + problem);
		}
		if (!started || operating || !problems.empty())
		{
			return false;
		}
		set_geometry(changed);
		set_functionalities();
		restartTc = (nullptr != tc);
		return true;
	}

	std::int32_t ImplementRuntime::condensed_state(const std::vector<bool> &states, std::size_t group) const
	{
		std::uint32_t value = 0;
		for (std::size_t i = 0; i < SECTIONS_PER_GROUP; i++)
		{
			const std::size_t section = group * SECTIONS_PER_GROUP + i;
			// 0 off, 1 on, 3 not installed
			const std::uint32_t state = (section < states.size()) ? (states[section] ? 1U : 0U) : 3U;
			value |= state << (2 * i);
		}
		return static_cast<std::int32_t>(value);
	}

	bool ImplementRuntime::tc_read(std::uint16_t element, std::uint16_t ddi, std::int32_t &value)
	{
		const std::size_t groups = (geometry.sections.size() + SECTIONS_PER_GROUP - 1) / SECTIONS_PER_GROUP;
		if ((ddop::DEVICE_ELEMENT == element) && (number(DataDescriptionIndex::ActualWorkState) == ddi))
		{
			value = (workingSections.end() != std::find(workingSections.begin(), workingSections.end(), true)) ? 1 : 0;
			return true;
		}
		if (ddop::BOOM_ELEMENT == element)
		{
			if (number(DataDescriptionIndex::ActualWorkingWidth) == ddi)
			{
				value = 0;
				for (std::size_t i = 0; i < workingSections.size(); i++)
				{
					value += workingSections[i] ? geometry.sections[i].width_mm : 0;
				}
				return true;
			}
			if (number(DataDescriptionIndex::TotalArea) == ddi)
			{
				value = static_cast<std::int32_t>(area_m2);
				return true;
			}
			if ((ddi >= ACTUAL_SECTIONS) && (ddi < ACTUAL_SECTIONS + groups))
			{
				value = condensed_state(workingSections, ddi - ACTUAL_SECTIONS);
				return true;
			}
			if (geometry.sectionControl && (number(DataDescriptionIndex::SectionControlState) == ddi))
			{
				value = automaticSections ? 1 : 0;
				return true;
			}
			if (geometry.sectionControl && (ddi >= SETPOINT_SECTIONS) && (ddi < SETPOINT_SECTIONS + groups))
			{
				value = condensed_state(tcSections, ddi - SETPOINT_SECTIONS);
				return true;
			}
		}
		return implement.tc_read(element, ddi, value);
	}

	bool ImplementRuntime::tc_write(std::uint16_t element, std::uint16_t ddi, std::int32_t value)
	{
		const std::size_t groups = (geometry.sections.size() + SECTIONS_PER_GROUP - 1) / SECTIONS_PER_GROUP;
		if (ddop::BOOM_ELEMENT == element)
		{
			if (number(DataDescriptionIndex::TotalArea) == ddi)
			{
				area_m2 = value; // the TC continues a task with the total it saved
				return true;
			}
			if (geometry.sectionControl && (number(DataDescriptionIndex::SectionControlState) == ddi))
			{
				return request_automatic_sections(1 == value);
			}
			if (geometry.sectionControl && (ddi >= SETPOINT_SECTIONS) && (ddi < SETPOINT_SECTIONS + groups))
			{
				for (std::size_t i = 0; i < SECTIONS_PER_GROUP; i++)
				{
					const std::size_t section = (ddi - SETPOINT_SECTIONS) * SECTIONS_PER_GROUP + i;
					const std::uint32_t state = (static_cast<std::uint32_t>(value) >> (2 * i)) & 3U;
					if ((section < tcSections.size()) && (3U != state)) // 3: leave it as it is
					{
						tcSections[section] = (1U == state);
					}
				}
				return true;
			}
		}
		return implement.tc_write(element, ddi, value);
	}

	bool ImplementRuntime::request_operation(bool on)
	{
		if (!on)
		{
			operating = false;
		}
		else if (started && (0 == activeReasons))
		{
			operating = true;
		}
		return on == operating;
	}

	bool ImplementRuntime::get_reason_active(SafeReason reason) const
	{
		return 0 != (activeReasons & bit(reason));
	}

	void ImplementRuntime::set_reason(SafeReason reason, bool active)
	{
		const bool wasActive = get_reason_active(reason);
		if (active && !wasActive)
		{
			activeReasons |= bit(reason);
			operating = false; // and nothing but the operator switches it on again
			implement.enter_safe_state(reason);
		}
		else if (!active && wasActive)
		{
			activeReasons &= ~bit(reason);
		}
	}

	std::optional<float> ImplementRuntime::read_speed()
	{
		// The interface forgets a sender that went silent, so what is there is fresh
		if (0 != speedMessages->get_number_received_machine_selected_speed_sources())
		{
			const std::uint32_t speed = speedMessages->get_received_machine_selected_speed(0)->get_machine_speed();
			if (speed <= MAX_VALID_SPEED)
			{
				return static_cast<float>(speed) * MM_PER_S_TO_KMH;
			}
		}
		if (0 != speedMessages->get_number_received_ground_based_speed_sources())
		{
			const std::uint32_t speed = speedMessages->get_received_ground_based_speed(0)->get_machine_speed();
			if (speed <= MAX_VALID_SPEED)
			{
				return static_cast<float>(speed) * MM_PER_S_TO_KMH;
			}
		}
		if (0 != speedMessages->get_number_received_wheel_based_speed_sources())
		{
			const std::uint32_t speed = speedMessages->get_received_wheel_based_speed(0)->get_machine_speed();
			if (speed <= MAX_VALID_SPEED)
			{
				return static_cast<float>(speed) * MM_PER_S_TO_KMH;
			}
		}
		return std::nullopt;
	}

	void ImplementRuntime::queue_event(const VtEvent &event)
	{
		LOCK_GUARD(Mutex, eventsMutex);
		if (events.size() < MAX_QUEUED_EVENTS)
		{
			events.push_back(event);
		}
	}

	bool ImplementRuntime::set_fault(const TroubleCode &code, bool active)
	{
		return (nullptr != diagnostics) && diagnostics->set_diagnostic_trouble_code_active(code, active);
	}

	void ImplementRuntime::tc_value_changed(std::uint16_t element, std::uint16_t ddi)
	{
		if ((nullptr != tc) && tc->get_is_connected()) // the client would keep them for later otherwise
		{
			tc->on_value_changed_trigger(element, ddi);
		}
	}

	bool ImplementRuntime::on_tc_read(std::uint16_t element, std::uint16_t ddi, std::int32_t &value, void *parent)
	{
		return static_cast<ImplementRuntime *>(parent)->tc_read(element, ddi, value);
	}

	bool ImplementRuntime::on_tc_write(std::uint16_t element, std::uint16_t ddi, std::int32_t value, void *parent)
	{
		return static_cast<ImplementRuntime *>(parent)->tc_write(element, ddi, value);
	}
}
