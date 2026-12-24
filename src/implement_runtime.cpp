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
#include <array>
#include <cmath>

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
		constexpr std::uint32_t SPEED_TIMEOUT_MS = 1200; // 2 messages per second are enough, and one of them can get lost. The standard has 10
		constexpr std::uint32_t MAX_VALID_SPEED = 0xFAFF; // above it: error or not available
		constexpr float MM_PER_S_TO_KMH = 0.0036f;
		constexpr std::uint32_t DISTANCE_MODULUS = 0xFB000000; // ISO 11783-7: goes on from 0 after 4 211 081 215 mm
		constexpr double MAX_DISTANCE_STEP_M = 50.0; // more than this at once is a restarted counter, not a distance
		constexpr std::uint32_t SERVICE_HOLD_MS = 300; // ISO 11783-6, H.2 and J.7.9: a held key counts as released after it
		constexpr std::uint32_t MIN_LIFTED_MS = 500; // shorter is a bouncing or broken work switch, not the operator
		constexpr float SIMULATION_MAX_SPEED_KMH = 50.0f;
		constexpr float SIMULATION_MAX_REAL_SPEED_KMH = 1.0f; // faster is not a test on the spot any more
		constexpr float SERVICE_MAX_SPEED_KMH = 0.5f; // a standing machine can still report a little
		constexpr std::uint32_t AUX_REPEAT_MS = 1500; // the state comes once per second, ISO 11783-6, J.7.9
		constexpr std::uint16_t MAX_AUX_ACTIVATIONS = 20; // more at once is a restarted counter
		constexpr std::uint32_t LANGUAGE_WAIT_MS = 3000; // for the answer of a VT that is there
		constexpr std::uint32_t NO_VT_WAIT_MS = 10000; // for a VT at all, then the TC gets the first language
		constexpr std::int32_t TRACTOR_TIMEOUT_MS = 1500; // the speed comes every 100 ms, a few lost ones must not stop the machine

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

		Direction direction(std::uint8_t value)
		{
			return (1 == value) ? Direction::Forward : ((0 == value) ? Direction::Reverse : Direction::Unknown); // 2: error, 3: not available
		}

		constexpr std::array<CANLibParameterGroupNumber, 3> SPEED_MESSAGES = { CANLibParameterGroupNumber::MachineSelectedSpeed,
			                                                                      CANLibParameterGroupNumber::GroundBasedSpeedAndDistance,
			                                                                      CANLibParameterGroupNumber::WheelBasedSpeedAndDistance };

		bool is_boolean(AuxType type)
		{
			switch (type)
			{
				case AuxType::BooleanLatching:
				case AuxType::BooleanMomentary:
				case AuxType::DualBooleanLatching:
				case AuxType::DualBooleanMomentary:
				case AuxType::DualBooleanLatchingUpOnly:
				case AuxType::DualBooleanLatchingDownpOnly:
					return true;
				default:
					return false;
			}
		}
	}

	/// The callbacks of the VT client get the client only, this one knows its runtime
	class ImplementRuntime::VtClient : public VirtualTerminalClient
	{
	public:
		VtClient(std::shared_ptr<PartneredControlFunction> partner, std::shared_ptr<InternalControlFunction> source, ImplementRuntime &ownerToUse) :
		  VirtualTerminalClient(partner, source), owner(ownerToUse) {}

		static bool read_pool(std::uint32_t, std::uint32_t offset, std::uint32_t count, std::uint8_t *buffer, void *parent)
		{
			const auto &client = *static_cast<VtClient *>(static_cast<VirtualTerminalClient *>(parent));
			return client.owner.implement.read_object_pool(client, client.owner.languages[client.owner.languageIndex], offset, count, buffer);
		}

		static std::vector<AssignedAuxiliaryFunction> load_aux(std::uint64_t name, std::uint16_t model, void *context)
		{
			auto &owner = *static_cast<ImplementRuntime *>(context);
			std::vector<AssignedAuxiliaryFunction> result;
			Mutex &mutex = owner.eventsMutex;
			LOCK_GUARD(Mutex, mutex);
			for (const AuxDevice &device : owner.auxDevices)
			{
				if ((name == device.name) && (model == device.model))
				{
					for (const auto &a : device.assignments)
					{
						result.emplace_back(a.functionId, a.inputId, a.type);
					}
				}
			}
			return result;
		}

		static void store_aux(std::uint64_t name, std::uint16_t model, const std::vector<AssignedAuxiliaryFunction> &functions, void *context)
		{
			auto &owner = *static_cast<ImplementRuntime *>(context);
			AuxDevice stored;
			stored.name = name;
			stored.model = model;
			for (const auto &f : functions)
			{
				stored.assignments.push_back({ f.functionObjectID, f.inputObjectID, f.functionType });
			}
			Mutex &mutex = owner.eventsMutex;
			LOCK_GUARD(Mutex, mutex);
			owner.auxInputs.clear(); // another input may have the same id
			auto &devices = owner.auxDevices;
			devices.erase(std::remove_if(devices.begin(), devices.end(), [&](const AuxDevice &d) { return (name == d.name) && (model == d.model); }), devices.end());
			if (!stored.assignments.empty())
			{
				devices.push_back(stored);
			}
			owner.auxChanged = true;
		}

		ImplementRuntime &owner;
	};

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

		const std::vector<std::string> languages = implement.languages();
		require(!languages.empty(), "languages(), at least one");
		for (const std::string &language : languages)
		{
			require((2 == language.size()) && std::all_of(language.begin(), language.end(), [](char c) { return (c >= 'a') && (c <= 'z'); }), "languages(), two lower case letters each");
		}
		if (!missing.empty())
		{
			return missing; // the rest needs the languages
		}

		const Capabilities capabilities = implement.capabilities();
		if (capabilities.virtualTerminal)
		{
			std::vector<std::string> versions;
			for (const std::string &language : languages)
			{
				const ObjectPool pool = implement.object_pool(language);
				require(((nullptr != pool.data) || pool.ownScaling) && (0 != pool.size), "object_pool(), because of Capabilities::virtualTerminal");
				require(!pool.version.empty() && (pool.version.size() <= 7), "ObjectPool::version, 1 to 7 characters");
				require(versions.end() == std::find(versions.begin(), versions.end(), pool.version), "ObjectPool::version, another one for each language");
				versions.push_back(pool.version);
			}
		}
		require(capabilities.auxFunctions.empty() || capabilities.virtualTerminal, "Capabilities::virtualTerminal, because of auxFunctions");
		if (capabilities.groundDrive)
		{
			require(implement.geometry().workSwitch, "Geometry::workSwitch, because of Capabilities::groundDrive");
			require((0 == capabilities.rateChannels) && !capabilities.documentationOnly, "no rates and no documentationOnly with Capabilities::groundDrive");
		}
		if (capabilities.documentationOnly)
		{
			require(!implement.geometry().sectionControl && (0 == capabilities.rateChannels), "no section control and no rates with Capabilities::documentationOnly");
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
			languages = implement.languages();
			languageIndex = 0;
			languageKnown = false;
			languageVtSeen = false;
			forcedLanguage.reset();
			auxDevices = capabilities.auxFunctions.empty() ? std::vector<AuxDevice>() : implement.load_aux_assignments();
			auxChanged = false;
			implement.enter_safe_state(SafeReason::Startup);

			// Nothing of these is there yet, so the machine can't be started before they are
			activeReasons = bit(SafeReason::AddressLost);
			activeReasons |= capabilities.virtualTerminal ? bit(SafeReason::VtLost) : 0;
			activeReasons |= capabilities.safeStateWithoutTractorSpeed ? bit(SafeReason::TractorLost) : 0;
			set_geometry(implement.geometry());
			operating = false;
			service = false;
			lifted_ms.reset();
			screenShown = false;
			currentSpeed_kmh = 0;
			simulatedSpeed_kmh.reset();
			lastSpeeds = SpeedSources();
			machineSelectedDistance.last.reset();
			groundDistance.last.reset();
			wheelDistance.last.reset();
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
				speedPort = canPort;
				machineSelectedMessage = groundMessage = wheelMessage = SpeedMessage();
				for (const auto parameterGroup : SPEED_MESSAGES)
				{
					CANNetworkManager::CANNetwork.add_global_parameter_group_number_callback(static_cast<std::uint32_t>(parameterGroup), on_speed_message, this);
				}
				gpsMessages = std::make_unique<NMEA2000MessageInterface>(nullptr, false, false, false, false, false, false, false); // too
				gpsMessages->initialize();

				if (capabilities.virtualTerminal || capabilities.taskController)
				{
					// The TC client also wants to know the VT, for the language
					std::vector<NAMEFilter> filter = { NAMEFilter(NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(NAME::Function::VirtualTerminal)) };
					if (!capabilities.auxFunctions.empty())
					{
						filter.emplace_back(NAME::NAMEParameters::FunctionInstance, 0); // only this VT assigns inputs, ISO 11783-6, J.7
					}
					vtPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(canPort, filter);
				}
				if (capabilities.virtualTerminal)
				{
					create_vt();
				}
				if (capabilities.taskController)
				{
					// ISO 11783-10, 6.7.1: normally the TC with function instance 0
					tcPartner = CANNetworkManager::CANNetwork.create_partnered_control_function(canPort, { NAMEFilter(NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(NAME::Function::TaskController)), NAMEFilter(NAME::NAMEParameters::FunctionInstance, 0) });
					for (const std::string &language : languages)
					{
						if (nullptr == build_device_description(implement, ecu->get_NAME(), language))
						{
							errors.emplace_back("extend_ddop() failed for the language " + language);
						}
					}
				}
				languageWait_ms = SystemTiming::get_timestamp_ms();
				languageRequest_ms = languageWait_ms - 1000;
				if ((nullptr != vtPartner) && (languages.size() > 1))
				{
					languageMessages = std::make_unique<LanguageCommandInterface>(ecu, vtPartner);
					languageMessages->initialize();
				}
				if (errors.empty())
				{
					update_language(languageWait_ms);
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
		functionalities.set_functionality_is_supported(Functionality::AuxNFunctions, 1, !capabilities.auxFunctions.empty());
		// The stack ignores the options of a functionality that is not there yet, so they come last
		for (AuxType type : capabilities.auxFunctions)
		{
			functionalities.set_aux_N_functions_option_state(static_cast<ControlFunctionFunctionalities::AuxNOptions>(1U << static_cast<std::uint8_t>(type)), true);
		}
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
		externalSections.assign(geometry.sections.size(), false);
		workingSections.assign(geometry.sections.size(), false);
		sectionSource = SectionSource::Operator;
	}

	void ImplementRuntime::create_vt()
	{
		vt = std::make_shared<VtClient>(vtPartner, ecu, *this);
		vt->get_vt_soft_key_event_dispatcher().add_listener([this](const VirtualTerminalClient::VTKeyEvent &event) {
			queue_event({ VtEvent::Type::SoftKey, event.objectID, event.keyNumber, event.keyEvent, 0 });
		});
		vt->get_vt_button_event_dispatcher().add_listener([this](const VirtualTerminalClient::VTKeyEvent &event) {
			queue_event({ VtEvent::Type::Button, event.objectID, event.keyNumber, event.keyEvent, 0 });
		});
		vt->get_vt_change_numeric_value_event_dispatcher().add_listener([this](const VirtualTerminalClient::VTChangeNumericValueEvent &event) {
			queue_event({ VtEvent::Type::Number, event.objectID, 0, VtEvent::Action::ButtonUnlatchedOrReleased, event.value });
		});
		vt->get_vt_change_active_mask_event_dispatcher().add_listener([this](const VirtualTerminalClient::VTChangeActiveMaskEvent &event) {
			LOCK_GUARD(Mutex, eventsMutex);
			screenErrors.push_back({ event.maskObjectID, event.errorObjectID, event.poolDeleted });
		});
		vt->get_vt_change_soft_key_mask_event_dispatcher().add_listener([this](const VirtualTerminalClient::VTChangeSoftKeyMaskEvent &event) {
			LOCK_GUARD(Mutex, eventsMutex);
			screenErrors.push_back({ event.softKeyMaskObjectID, NULL_OBJECT_ID, event.poolDeleted });
		});
		if (!capabilities.auxFunctions.empty())
		{
			vt->set_auxiliary_functions_enabled(true);
			vt->set_auxiliary_assignment_callbacks(VtClient::load_aux, VtClient::store_aux, this);
			vt->get_auxiliary_function_event_dispatcher().add_listener([this](const VirtualTerminalClient::AuxiliaryFunctionEvent &event) {
				queue_aux(event);
			});
		}
	}

	void ImplementRuntime::begin_vt()
	{
		const ObjectPool pool = implement.object_pool(languages[languageIndex]);
		if (pool.ownScaling)
		{
			vt->register_object_pool_data_chunk_callback(0, pool.size, VtClient::read_pool, pool.version);
		}
		else
		{
			vt->set_object_pool(0, pool.data, pool.size, pool.version);
			vt->set_object_pool_scaling(0, pool.dataMaskSize, pool.softKeyHeight);
		}
		vt->initialize(false); // no thread, update() runs it
	}

	std::optional<std::size_t> ImplementRuntime::wanted_language(std::uint32_t now_ms)
	{
		if (forcedLanguage.has_value())
		{
			return forcedLanguage;
		}
		if (nullptr == languageMessages)
		{
			return 0;
		}
		if (0 != languageMessages->get_language_command_timestamp())
		{
			std::string code = languageMessages->get_language_code();
			std::transform(code.begin(), code.end(), code.begin(), [](char c) { return ((c >= 'A') && (c <= 'Z')) ? static_cast<char>(c - 'A' + 'a') : c; });
			const auto found = std::find(languages.begin(), languages.end(), code);
			return (languages.end() == found) ? 0 : static_cast<std::size_t>(found - languages.begin());
		}
		if (languageKnown)
		{
			return std::nullopt; // the first one was chosen without an answer, that is still the best we know
		}
		const bool vtThere = vtPartner->get_address_valid() && ecu->get_address_valid();
		if (vtThere && !languageVtSeen)
		{
			languageVtSeen = true;
			languageWait_ms = now_ms;
		}
		if (vtThere && (now_ms - languageRequest_ms >= 1000))
		{
			languageRequest_ms = now_ms;
			languageMessages->send_request_language_command();
		}
		if (now_ms - languageWait_ms >= (languageVtSeen ? LANGUAGE_WAIT_MS : NO_VT_WAIT_MS))
		{
			return 0;
		}
		return std::nullopt;
	}

	void ImplementRuntime::update_language(std::uint32_t now_ms)
	{
		const auto wanted = wanted_language(now_ms);
		if (!wanted.has_value() || (languageKnown && (wanted.value() == languageIndex)))
		{
			return;
		}
		if (languageKnown)
		{
			if (operating || service)
			{
				return; // it takes the screen away, so it has to wait
			}
			if (nullptr != vt)
			{
				vt->terminate(); // before the index changes, the CAN thread may be reading the old pool
			}
			restartTc = (nullptr != tc);
		}
		languageIndex = wanted.value();
		if (nullptr != vt)
		{
			begin_vt();
		}
		if ((nullptr != tcPartner) && !languageKnown)
		{
			start_tc();
		}
		languageKnown = true;
	}

	bool ImplementRuntime::set_language(const std::string &language)
	{
		const auto found = std::find(languages.begin(), languages.end(), language);
		if (language.empty())
		{
			forcedLanguage.reset();
		}
		else if (languages.end() != found)
		{
			forcedLanguage = static_cast<std::size_t>(found - languages.begin());
		}
		return language.empty() || (languages.end() != found);
	}

	bool ImplementRuntime::start_tc()
	{
		auto description = build_device_description(implement, ecu->get_NAME(), languages[languageIndex]);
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
		service = false;
		implement.enter_safe_state(SafeReason::Shutdown); // first, whatever happens to the bus below

		if (nullptr != tc)
		{
			tc->terminate();
			tc.reset();
		}
		if (nullptr != vt)
		{
			vt->terminate(); // stores the last assignments
			vt.reset();
			save_aux();
		}
		languageMessages.reset();
		gpsMessages.reset();
		for (const auto parameterGroup : SPEED_MESSAGES)
		{
			CANNetworkManager::CANNetwork.remove_global_parameter_group_number_callback(static_cast<std::uint32_t>(parameterGroup), on_speed_message, this);
		}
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
		auxEvents.clear();
		auxInputs.clear();
		screenErrors.clear();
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
		gpsMessages->update();
		read_speed(in);
		if (simulatedSpeed_kmh.has_value())
		{
			lastSpeed_ms = now_ms;
			speedSeen = true;
		}
		update_language(now_ms);
		if ((nullptr != vt) && languageKnown)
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
			auxEvents.clear();
			auxInputs.clear();
		}
		screenShown = vtConnected && (vt->get_active_working_set_master_address() == ecu->get_address());
		std::vector<VtScreenError> newErrors;
		{
			LOCK_GUARD(Mutex, eventsMutex);
			newErrors.swap(screenErrors);
			if (!newErrors.empty())
			{
				events.clear(); // pressed on a screen that may not be there, or before the machine stopped
				auxEvents.clear();
			}
		}
		for (const VtScreenError &error : newErrors)
		{
			set_reason(SafeReason::ScreenError, true);
			implement.on_vt_screen_error(error);
		}
		set_reason(SafeReason::ScreenError, false);
		set_reason(SafeReason::AddressLost, !ecu->get_address_valid());
		set_reason(SafeReason::VtLost, capabilities.virtualTerminal && !vtConnected);
		// Signed, because a message can come after now_ms was read
		set_reason(SafeReason::TractorLost, capabilities.safeStateWithoutTractorSpeed && (!speedSeen || (static_cast<std::int32_t>(now_ms - lastSpeed_ms) > TRACTOR_TIMEOUT_MS)));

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
		std::vector<AuxEvent> newAuxEvents;
		{
			LOCK_GUARD(Mutex, eventsMutex);
			newEvents.swap(events);
			newAuxEvents.swap(auxEvents);
		}
		for (const auto &event : newEvents)
		{
			implement.on_vt_event(event);
		}
		for (const auto &event : newAuxEvents)
		{
			implement.on_aux_event(event);
		}
		save_aux();
		update_service(now_ms);

		// 4. The machine
		in.vtConnected = vtConnected;
		in.screenShown = screenShown;
		in.inWorkPosition = !geometry.workSwitch || implement.read_work_switch();
		if (!in.inWorkPosition)
		{
			lifted_ms = lifted_ms.value_or(now_ms);
		}
		else if (lifted_ms.has_value())
		{
			if (capabilities.groundDrive && (now_ms - lifted_ms.value() >= MIN_LIFTED_MS))
			{
				request_operation(true); // the operator lowered it. Refused while there is a reason for the safe state
			}
			lifted_ms.reset();
		}
		in.operating = operating;
		in.service = service;
		decide_sections(in);
		implement.tick(in);
	}

	void ImplementRuntime::decide_sections(Inputs &in)
	{
		bool lost = (SectionSource::TaskController == sectionSource) && !in.tcConnected;
		if (SectionSource::External == sectionSource)
		{
			const auto external = implement.external_sections();
			lost = !external.has_value() || (external.value().size() != selectedSections.size());
			externalSections = lost ? externalSections : external.value();
		}
		const std::vector<bool> &automatic = (SectionSource::External == sectionSource) ? externalSections : tcSections;
		if (lost)
		{
			// The operator goes on from what the source did last, so no section opens by itself when it goes away
			for (std::size_t i = 0; i < selectedSections.size(); i++)
			{
				selectedSections[i] = selectedSections[i] && automatic[i];
			}
			sectionSource = SectionSource::Operator;
		}
		in.sectionSource = sectionSource;

		const std::vector<bool> before = workingSections;
		std::int32_t width_mm = 0;
		for (std::size_t i = 0; i < workingSections.size(); i++)
		{
			workingSections[i] = (operating || capabilities.documentationOnly) && in.inWorkPosition && selectedSections[i] && ((SectionSource::Operator == sectionSource) || automatic[i]);
			width_mm += workingSections[i] ? geometry.sections[i].width_mm : 0;
		}
		in.sections = workingSections;
		const bool counts = SpeedSource::Simulated != in.speedSource; // a test is no work
		area_m2 += !counts ? 0.0 : static_cast<double>(in.speed_kmh.value_or(0.0f)) / 3.6 * in.elapsed_s * width_mm / 1000.0;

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

	bool ImplementRuntime::request_automatic_sections(bool on, SectionSource source)
	{
		const SectionSource wanted = on ? source : SectionSource::Operator;
		if (wanted == sectionSource)
		{
			return true;
		}
		bool possible = !on;
		if (on && geometry.sectionControl && (SectionSource::Operator == sectionSource))
		{
			possible = (SectionSource::TaskController == source) ? ((nullptr != tc) && tc->get_is_connected()) : implement.external_sections().has_value();
		}
		if (possible)
		{
			sectionSource = wanted;
			// Nothing works until the source says so
			tcSections.assign(tcSections.size(), false);
			externalSections.assign(externalSections.size(), false);
			tc_value_changed(ddop::BOOM_ELEMENT, number(DataDescriptionIndex::SectionControlState));
		}
		return possible;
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
				value = (SectionSource::TaskController == sectionSource) ? 1 : 0;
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
				if ((1 != value) && (SectionSource::External == sectionSource))
				{
					return true; // it is off for the TC already
				}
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
		else if (started && (0 == activeReasons) && !capabilities.documentationOnly)
		{
			operating = true;
			service = false;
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
			service = false;
			implement.enter_safe_state(reason);
		}
		else if (!active && wasActive)
		{
			activeReasons &= ~bit(reason);
		}
	}

	bool ImplementRuntime::begin_service(Service mode)
	{
		const bool reachable = (Service::WhileHeld == mode) || screenShown;
		if (started && !operating && !service && reachable && !capabilities.documentationOnly && !get_reason_active(SafeReason::StopAll) && (currentSpeed_kmh <= SERVICE_MAX_SPEED_KMH))
		{
			service = true;
			serviceMode = mode;
			serviceHeld_ms = SystemTiming::get_timestamp_ms();
			return true;
		}
		return false;
	}

	bool ImplementRuntime::hold_service()
	{
		if (service)
		{
			serviceHeld_ms = SystemTiming::get_timestamp_ms();
		}
		return service;
	}

	void ImplementRuntime::update_service(std::uint32_t now_ms)
	{
		const bool held = (Service::WhileHeld == serviceMode) ? (now_ms - serviceHeld_ms <= SERVICE_HOLD_MS) : screenShown;
		service = service && held && (currentSpeed_kmh <= SERVICE_MAX_SPEED_KMH);
	}

	std::optional<double> ImplementRuntime::DistanceCounter::take(std::uint32_t raw)
	{
		if (raw >= DISTANCE_MODULUS)
		{
			last.reset();
			return std::nullopt; // error or not available
		}
		const std::uint32_t before = last.value_or(raw);
		last = raw;
		const std::uint32_t step_mm = (raw >= before) ? (raw - before) : (raw + (DISTANCE_MODULUS - before));
		const double step_m = step_mm / 1000.0;
		return (step_m <= MAX_DISTANCE_STEP_M) ? step_m : 0.0;
	}

	SpeedSources ImplementRuntime::read_speeds()
	{
		SpeedSources result;
		SpeedMessage machineSelected, ground, wheel;
		{
			LOCK_GUARD(Mutex, eventsMutex);
			machineSelected = machineSelectedMessage;
			ground = groundMessage;
			wheel = wheelMessage;
		}
		auto read = [this](const SpeedMessage &message, SpeedSource source, DistanceCounter &counter) -> std::optional<Speed> {
			if (!message.received || (message.speed_mm_s > MAX_VALID_SPEED) || SystemTiming::time_expired_ms(message.time_ms, SPEED_TIMEOUT_MS))
			{
				counter.last.reset();
				return std::nullopt;
			}
			// The time of the message and not now, or the tractor would be lost later than TRACTOR_TIMEOUT_MS
			lastSpeed_ms = (!speedSeen || (static_cast<std::int32_t>(message.time_ms - lastSpeed_ms) > 0)) ? message.time_ms : lastSpeed_ms;
			speedSeen = true;
			Speed speed;
			speed.source = source;
			speed.kmh = static_cast<float>(message.speed_mm_s) * MM_PER_S_TO_KMH;
			speed.direction = direction(message.direction);
			speed.distance_m = counter.take(message.distance_mm);
			return speed;
		};
		result.machineSelected = read(machineSelected, SpeedSource::MachineSelected, machineSelectedDistance);
		result.ground = read(ground, SpeedSource::Ground, groundDistance);
		result.wheel = read(wheel, SpeedSource::Wheel, wheelDistance);
		const auto gps = gpsMessages->get_received_course_speed_over_ground_message(0);
		if ((nullptr != gps) && (gps->get_raw_speed_over_ground() <= 0xFFFC)) // above it: error or not available
		{
			Speed speed;
			speed.source = SpeedSource::Gps;
			speed.kmh = static_cast<float>(gps->get_raw_speed_over_ground()) * 0.036f; // 0.01 m/s
			result.gps = speed;
		}
		return result;
	}

	void ImplementRuntime::on_speed_message(const CANMessage &message, void *parent)
	{
		auto &owner = *static_cast<ImplementRuntime *>(parent);
		if ((message.get_can_port_index() != owner.speedPort) || (CAN_DATA_LENGTH != message.get_data_length()))
		{
			return;
		}
		SpeedMessage current;
		current.speed_mm_s = message.get_uint16_at(0);
		current.distance_mm = message.get_uint32_at(2);
		current.direction = message.get_uint8_at(7) & 0x03;
		current.time_ms = SystemTiming::get_timestamp_ms();
		current.sender = message.get_identifier().get_source_address();
		current.received = true;

		Mutex &mutex = owner.eventsMutex;
		LOCK_GUARD(Mutex, mutex);
		const auto parameterGroup = static_cast<CANLibParameterGroupNumber>(message.get_identifier().get_parameter_group_number());
		SpeedMessage &last = (CANLibParameterGroupNumber::MachineSelectedSpeed == parameterGroup) ? owner.machineSelectedMessage :
		                                                                                          ((CANLibParameterGroupNumber::GroundBasedSpeedAndDistance == parameterGroup) ? owner.groundMessage : owner.wheelMessage);
		// Two senders have two distance counters: stay with the first one as long as it is there
		if (!last.received || (last.sender == current.sender) || SystemTiming::time_expired_ms(last.time_ms, SPEED_TIMEOUT_MS))
		{
			last = current;
		}
	}

	void ImplementRuntime::read_speed(Inputs &in)
	{
		in.speeds = read_speeds();
		in.speeds.own = implement.own_speed();
		if (in.speeds.own.has_value() && (!std::isfinite(in.speeds.own->kmh) || (in.speeds.own->kmh < 0.0f)))
		{
			in.speeds.own.reset(); // broken, so the next one in the order is used
		}
		lastSpeeds = in.speeds;
		const auto speed = implement.choose_speed(in.speeds);
		currentSpeed_kmh = 0;
		if (speed.has_value() && std::isfinite(speed->kmh) && (speed->kmh >= 0.0f))
		{
			currentSpeed_kmh = speed->kmh;
			in.speed_kmh = speed->kmh;
			in.speedSource = speed->source;
			in.direction = speed->direction;
			in.distance_m = speed->distance_m.value_or(static_cast<double>(speed->kmh) / 3.6 * in.elapsed_s);
		}
		if (!simulatedSpeed_kmh.has_value())
		{
			return;
		}
		if (get_moving(in.speeds))
		{
			simulatedSpeed_kmh.reset();
			operating = false; // it was a test on the spot, the work in the field needs a START of its own
			return;
		}
		in.speed_kmh = simulatedSpeed_kmh;
		in.speedSource = SpeedSource::Simulated;
		in.direction = Direction::Forward;
		in.distance_m = static_cast<double>(simulatedSpeed_kmh.value()) / 3.6 * in.elapsed_s;
	}

	bool ImplementRuntime::get_moving(const SpeedSources &speeds) const
	{
		// Not only the chosen one: a wheel sensor of the machine can be broken. GPS drifts on a standing machine, so it does not count
		const auto moving = [](const std::optional<Speed> &speed) { return speed.has_value() && (speed->kmh > SIMULATION_MAX_REAL_SPEED_KMH); };
		return (currentSpeed_kmh > SIMULATION_MAX_REAL_SPEED_KMH) || moving(speeds.machineSelected) || moving(speeds.ground) || moving(speeds.wheel) || moving(speeds.own);
	}

	bool ImplementRuntime::simulate_speed(std::optional<float> kmh)
	{
		if (!kmh.has_value())
		{
			simulatedSpeed_kmh.reset();
			return true;
		}
		const bool valid = std::isfinite(kmh.value()) && (kmh.value() >= 0.0f) && (kmh.value() <= SIMULATION_MAX_SPEED_KMH);
		const bool canStart = simulatedSpeed_kmh.has_value() || (!operating && !get_moving(lastSpeeds));
		if (!started || !valid || !canStart)
		{
			return false;
		}
		simulatedSpeed_kmh = kmh;
		return true;
	}

	void ImplementRuntime::queue_aux(const VirtualTerminalClient::AuxiliaryFunctionEvent &event)
	{
		AuxEvent result;
		result.functionId = event.function.functionObjectID;
		result.type = event.function.functionType;
		result.value1 = event.value1;
		result.value2 = event.value2;
		LOCK_GUARD(Mutex, eventsMutex);
		// Value 2 of a boolean input counts how often it was switched on (Table J.5), and the state is repeated every second.
		// What we see first, after a gap or from another input is only where we start: a switch that was left on, a joystick
		// that restarted or a new assignment is nothing the operator did now.
		const std::uint32_t now_ms = SystemTiming::get_timestamp_ms();
		const AuxInput current = { result.functionId, event.function.inputObjectID, result.value2, now_ms };
		const auto previous = std::find_if(auxInputs.begin(), auxInputs.end(), [&](const AuxInput &i) { return i.functionId == current.functionId; });
		if (auxInputs.end() == previous)
		{
			auxInputs.push_back(current);
		}
		else
		{
			const auto times = static_cast<std::uint16_t>(current.count - previous->count);
			result.activated = is_boolean(result.type) && (0 != result.value1) && (previous->inputId == current.inputId) &&
			  (now_ms - previous->time_ms <= AUX_REPEAT_MS) && (0 != times) && (times <= MAX_AUX_ACTIVATIONS);
			*previous = current;
		}
		if (auxEvents.size() < MAX_QUEUED_EVENTS)
		{
			auxEvents.push_back(result);
		}
	}

	void ImplementRuntime::save_aux()
	{
		std::vector<AuxDevice> devices;
		{
			LOCK_GUARD(Mutex, eventsMutex);
			if (!auxChanged)
			{
				return;
			}
			auxChanged = false;
			devices = auxDevices;
		}
		implement.save_aux_assignments(devices);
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
