#if WITH_DEV_AUTOMATION_TESTS

#include "FlightDynamics/C152AircraftConfiguration.h"
#include "FlightDynamics/FixedThrottleFlightPathSolver.h"
#include "Misc/AutomationTest.h"

#include <cmath>

namespace FixedThrottleFlightPathSolverTestData
{
	bool IsFixedThrottleValueNear(
		const double Actual,
		const double Expected,
		const double Tolerance = 1.0e-6)
	{
		return std::abs(Actual - Expected)
			<= Tolerance;
	}

	bool TryCreateBaselineInputs(
		C152::FlightDynamics::FC152AircraftConfiguration&
		OutAircraftConfiguration,
		C152::FlightDynamics::FPropulsionModelConfiguration&
		OutPropulsionConfiguration,
		C152::FlightDynamics::FAtmosphereState&
		OutAtmosphere)
	{
		using namespace C152::FlightDynamics;

		const FC152AircraftConfiguration AircraftConfiguration =
			FC152AircraftConfiguration::Create1979Model152();

		FPowerplantModelConfiguration PowerplantConfiguration{};

		if (!AircraftConfiguration
			.TryGetDevelopmentPowerplantConfiguration(
				PowerplantConfiguration))
		{
			return false;
		}

		FAtmosphereState Atmosphere{};

		if (!FStandardAtmosphere::TryEvaluate(
			0.0,
			Atmosphere))
		{
			return false;
		}

		OutAircraftConfiguration =
			AircraftConfiguration;

		OutPropulsionConfiguration =
			PowerplantConfiguration.Propulsion;

		OutAtmosphere =
			Atmosphere;

		return true;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FFixedThrottleFlightPathValidationTest,
	"C152FlightSim.FlightDynamics."
	"FixedThrottle.Validation",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FFixedThrottleFlightPathValidationTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FFixedThrottleFlightPathRequest Request{};

	TestFalse(
		TEXT("Default request is invalid without airspeed"),
		Request.IsValid());

	Request.TrueAirspeedMetersPerSecond =
		30.0;

	TestTrue(
		TEXT("Valid power-off request is accepted"),
		Request.IsValid());

	Request.FixedThrottle =
		1.01;

	TestFalse(
		TEXT("Throttle above one is rejected"),
		Request.IsValid());

	FFixedThrottleFlightPathSolverSettings Settings{};

	TestTrue(
		TEXT("Default fixed-throttle settings are valid"),
		Settings.IsValid());

	Settings.BracketScanIntervalCount =
		1;

	TestFalse(
		TEXT("Insufficient bracket scan resolution is rejected"),
		Settings.IsValid());

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FFixedThrottleMaximumGlideTest,
	"C152FlightSim.FlightDynamics."
	"FixedThrottle.MaximumGlide",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FFixedThrottleMaximumGlideTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!FixedThrottleFlightPathSolverTestData::
		TryCreateBaselineInputs(
			AircraftConfiguration,
			PropulsionConfiguration,
			Atmosphere))
	{
		AddError(
			TEXT("Failed to create fixed-throttle inputs."));

		return false;
	}

	FAircraftMassProperties ReferenceMassProperties =
		AircraftConfiguration
		.DevelopmentMassPropertiesEstimate;

	ReferenceMassProperties.MassKilograms =
		AircraftConfiguration.Performance
		.ReferenceMassKilograms;

	FFixedThrottleFlightPathRequest Request{};

	Request.TrueAirspeedMetersPerSecond =
		AircraftConfiguration.Performance
		.MaximumGlideSpeedIndicatedMetersPerSecond;

	Request.FixedThrottle =
		0.0;

	Request.InitialAngleOfAttackRadians =
		DegreesToRadians(8.0);

	FSteadyFlightTrimResult Result{};

	const bool bSolved =
		FFixedThrottleFlightPathSolver::TrySolve(
			AircraftConfiguration
			.DevelopmentAerodynamicEstimate,
			PropulsionConfiguration,
			ReferenceMassProperties,
			Atmosphere,
			Request,
			Result);

	TestTrue(
		TEXT("Published maximum-glide condition converges"),
		bSolved);

	if (!bSolved)
	{
		return false;
	}

	TestTrue(
		TEXT("Maximum-glide residual meets tolerance"),
		Result.NormalizedResidual <= 1.0e-8);

	TestTrue(
		TEXT("Maximum glide remains power off"),
		FixedThrottleFlightPathSolverTestData::
		IsFixedThrottleValueNear(
			Result.Throttle,
			0.0)
		&& FixedThrottleFlightPathSolverTestData::
		IsFixedThrottleValueNear(
			Result.Propulsion.BrakePowerWatts,
			0.0));

	TestTrue(
		TEXT("Maximum glide produces a descending flight path"),
		Result.FlightPathAngleRadians < 0.0);

	const double GlideRatio =
		1.0
		/ std::tan(
			-Result.FlightPathAngleRadians);

	TestTrue(
		TEXT("Maximum-glide ratio matches published estimate"),
		FixedThrottleFlightPathSolverTestData::
		IsFixedThrottleValueNear(
			GlideRatio,
			9.72,
			0.02));

	TestTrue(
		TEXT("Maximum-glide angle of attack is deterministic"),
		FixedThrottleFlightPathSolverTestData::
		IsFixedThrottleValueNear(
			Result.AngleOfAttackRadians,
			0.1289699377,
			1.0e-6));

	TestTrue(
		TEXT("Maximum-glide flight-path angle is deterministic"),
		FixedThrottleFlightPathSolverTestData::
		IsFixedThrottleValueNear(
			Result.FlightPathAngleRadians,
			-0.1025496679,
			1.0e-6));

	const FVector3 VelocityNed =
		Result.AircraftState.AttitudeBodyToNed
		.RotateVector(
			Result.AircraftState
			.VelocityBodyMetersPerSecond);

	TestTrue(
		TEXT("Power-off glide produces positive NED down velocity"),
		VelocityNed.Z > 0.0);

	TestTrue(
		TEXT("NED vertical velocity matches flight-path angle"),
		FixedThrottleFlightPathSolverTestData::
		IsFixedThrottleValueNear(
			VelocityNed.Z,
			-Request.TrueAirspeedMetersPerSecond
			* std::sin(
				Result.FlightPathAngleRadians)));

	return true;
}

#endif