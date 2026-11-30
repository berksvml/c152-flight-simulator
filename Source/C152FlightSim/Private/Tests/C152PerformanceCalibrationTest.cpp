#if WITH_DEV_AUTOMATION_TESTS

#include "FlightDynamics/C152AircraftConfiguration.h"
#include "FlightDynamics/SteadyFlightTrimSolver.h"
#include "FlightDynamics/StandardAtmosphere.h"
#include "Misc/AutomationTest.h"

#include <cmath>

namespace C152PerformanceCalibrationTestData
{
	bool IsC152PerformanceValueNear(
		const double Actual,
		const double Expected,
		const double Tolerance = 1.0e-6)
	{
		return std::abs(Actual - Expected)
			<= Tolerance;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152CruiseReferencePerformanceTest,
	"C152FlightSim.FlightDynamics."
	"Performance.CruiseReference",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152CruiseReferencePerformanceTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	const FC152AircraftConfiguration AircraftConfiguration =
		FC152AircraftConfiguration::Create1979Model152();

	FPowerplantModelConfiguration PowerplantConfiguration{};

	if (!AircraftConfiguration
		.TryGetDevelopmentPowerplantConfiguration(
			PowerplantConfiguration))
	{
		AddError(
			TEXT("Failed to create powerplant configuration."));

		return false;
	}

	FAtmosphereState Atmosphere{};

	if (!FStandardAtmosphere::TryEvaluate(
		AircraftConfiguration.Performance
		.CruisePressureAltitudeMeters,
		Atmosphere))
	{
		AddError(
			TEXT("Failed to evaluate cruise atmosphere."));

		return false;
	}

	FAircraftMassProperties ReferenceMassProperties =
		AircraftConfiguration
		.DevelopmentMassPropertiesEstimate;

	ReferenceMassProperties.MassKilograms =
		AircraftConfiguration.Performance
		.ReferenceMassKilograms;

	FSteadyFlightTrimRequest TrimRequest{};

	TrimRequest.TrueAirspeedMetersPerSecond =
		AircraftConfiguration.Performance
		.CruiseTrueAirspeedMetersPerSecond;

	TrimRequest.InitialAngleOfAttackRadians =
		DegreesToRadians(1.0);

	TrimRequest.InitialElevatorRadians =
		DegreesToRadians(-2.0);

	TrimRequest.InitialThrottle =
		0.95;

	FSteadyFlightTrimResult TrimResult{};

	const bool bTrimSolved =
		FSteadyFlightTrimSolver::TrySolve(
			AircraftConfiguration
			.DevelopmentAerodynamicEstimate,
			PowerplantConfiguration.Propulsion,
			ReferenceMassProperties,
			Atmosphere,
			TrimRequest,
			TrimResult);

	TestTrue(
		TEXT("Published cruise condition reaches steady trim"),
		bTrimSolved);

	if (!bTrimSolved)
	{
		return false;
	}

	const double RequiredBrakePowerFraction =
		TrimResult.Propulsion.BrakePowerWatts
		/ PowerplantConfiguration.Propulsion
		.RatedPowerWatts;

	TestTrue(
		TEXT("Cruise trim residual meets solver tolerance"),
		TrimResult.NormalizedResidual <= 1.0e-8);

	TestTrue(
		TEXT("Required brake power matches published 75 percent"),
		C152PerformanceCalibrationTestData::
		IsC152PerformanceValueNear(
			RequiredBrakePowerFraction,
			AircraftConfiguration.Performance
			.CruisePowerFraction,
			0.001));

	const double DensityPowerScale =
		Atmosphere.DensityKilogramsPerCubicMeter
		/ PowerplantConfiguration.Propulsion
		.SeaLevelDensityKilogramsPerCubicMeter;

	const double ExpectedThrottle =
		AircraftConfiguration.Performance
		.CruisePowerFraction
		/ DensityPowerScale;

	TestTrue(
		TEXT("Cruise throttle reflects altitude power scaling"),
		C152PerformanceCalibrationTestData::
		IsC152PerformanceValueNear(
			TrimResult.Throttle,
			ExpectedThrottle,
			0.002));

	TestTrue(
		TEXT("Cruise solution remains inside throttle authority"),
		TrimResult.Throttle >= 0.0
		&& TrimResult.Throttle <= 1.0);

	return true;
}

#endif