#if WITH_DEV_AUTOMATION_TESTS

#include "FlightDynamics/C152AircraftConfiguration.h"
#include "FlightDynamics/SteadyFlightPerformanceSweep.h"
#include "Misc/AutomationTest.h"

#include <cmath>

namespace SteadyFlightPerformanceSweepTestData
{
	bool IsSteadyFlightSweepValueNear(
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
	FSteadyFlightPerformanceSweepValidationTest,
	"C152FlightSim.FlightDynamics."
	"PerformanceSweep.Validation",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FSteadyFlightPerformanceSweepValidationTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FSteadyFlightSweepRequest Request{};

	TestFalse(
		TEXT("Default sweep request is invalid"),
		Request.IsValid());

	Request.FirstPointTrimRequest
		.TrueAirspeedMetersPerSecond =
		28.0;

	Request.MaximumTrueAirspeedMetersPerSecond =
		32.0;

	Request.TrueAirspeedIncrementMetersPerSecond =
		2.0;

	TestTrue(
		TEXT("Aligned speed sweep is valid"),
		Request.IsValid());

	Request.MaximumTrueAirspeedMetersPerSecond =
		31.0;

	TestFalse(
		TEXT("Non-aligned speed range is rejected"),
		Request.IsValid());

	Request.MaximumTrueAirspeedMetersPerSecond =
		32.0;

	Request.TrueAirspeedIncrementMetersPerSecond =
		0.0;

	TestFalse(
		TEXT("Zero speed increment is rejected"),
		Request.IsValid());

	Request.TrueAirspeedIncrementMetersPerSecond =
		2.0;

	Request.SolverSettings.MaximumIterations =
		0;

	TestFalse(
		TEXT("Invalid solver settings are rejected"),
		Request.IsValid());

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FSteadyFlightPerformanceSweepLevelFlightTest,
	"C152FlightSim.FlightDynamics."
	"PerformanceSweep.LevelFlight",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FSteadyFlightPerformanceSweepLevelFlightTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!SteadyFlightPerformanceSweepTestData::
		TryCreateBaselineInputs(
			AircraftConfiguration,
			PropulsionConfiguration,
			Atmosphere))
	{
		AddError(
			TEXT("Failed to create baseline sweep inputs."));

		return false;
	}

	FSteadyFlightSweepRequest Request{};

	Request.FirstPointTrimRequest
		.TrueAirspeedMetersPerSecond =
		28.0;

	Request.MaximumTrueAirspeedMetersPerSecond =
		32.0;

	Request.TrueAirspeedIncrementMetersPerSecond =
		2.0;

	FSteadyFlightSweepResult Result{};

	const bool bSweepEvaluated =
		FSteadyFlightPerformanceSweep::TryEvaluate(
			AircraftConfiguration
			.DevelopmentAerodynamicEstimate,
			PropulsionConfiguration,
			AircraftConfiguration
			.DevelopmentMassPropertiesEstimate,
			Atmosphere,
			Request,
			Result);

	TestTrue(
		TEXT("Baseline level-flight sweep evaluates"),
		bSweepEvaluated);

	if (!bSweepEvaluated)
	{
		return false;
	}

	TestTrue(
		TEXT("Sweep contains three requested points"),
		Result.Points.size() == 3);

	if (Result.Points.size() != 3)
	{
		return false;
	}

	TestTrue(
		TEXT("All baseline sweep points converge"),
		Result.ConvergedPointCount == 3
		&& Result.Points[0].bTrimConverged
		&& Result.Points[1].bTrimConverged
		&& Result.Points[2].bTrimConverged);

	TestTrue(
		TEXT("Sweep airspeeds are deterministic"),
		SteadyFlightPerformanceSweepTestData::
		IsSteadyFlightSweepValueNear(
			Result.Points[0]
			.TrueAirspeedMetersPerSecond,
			28.0)
		&& SteadyFlightPerformanceSweepTestData::
		IsSteadyFlightSweepValueNear(
			Result.Points[1]
			.TrueAirspeedMetersPerSecond,
			30.0)
		&& SteadyFlightPerformanceSweepTestData::
		IsSteadyFlightSweepValueNear(
			Result.Points[2]
			.TrueAirspeedMetersPerSecond,
			32.0));

	bool bAllResidualsMeetTolerance = true;

	for (const FSteadyFlightSweepPoint& Point :
		Result.Points)
	{
		bAllResidualsMeetTolerance =
			bAllResidualsMeetTolerance
			&& Point.bTrimConverged
			&& Point.TrimResult.NormalizedResidual
			<= Request.SolverSettings
			.NormalizedResidualTolerance;
	}

	TestTrue(
		TEXT("Every converged point meets trim tolerance"),
		bAllResidualsMeetTolerance);

	const FSteadyFlightTrimResult& MiddlePoint =
		Result.Points[1].TrimResult;

	TestTrue(
		TEXT("Thirty-meter-per-second angle of attack is deterministic"),
		SteadyFlightPerformanceSweepTestData::
		IsSteadyFlightSweepValueNear(
			MiddlePoint.AngleOfAttackRadians,
			0.1108373201,
			1.0e-6));

	TestTrue(
		TEXT("Thirty-meter-per-second throttle is deterministic"),
		SteadyFlightPerformanceSweepTestData::
		IsSteadyFlightSweepValueNear(
			MiddlePoint.Throttle,
			0.3323451575,
			1.0e-6));

	FSteadyFlightSweepRequest InvalidRequest =
		Request;

	InvalidRequest.TrueAirspeedIncrementMetersPerSecond =
		0.0;

	FSteadyFlightSweepResult PreservedResult{};

	PreservedResult.ConvergedPointCount =
		7;

	TestFalse(
		TEXT("Invalid sweep request is rejected"),
		FSteadyFlightPerformanceSweep::TryEvaluate(
			AircraftConfiguration
			.DevelopmentAerodynamicEstimate,
			PropulsionConfiguration,
			AircraftConfiguration
			.DevelopmentMassPropertiesEstimate,
			Atmosphere,
			InvalidRequest,
			PreservedResult));

	TestTrue(
		TEXT("Rejected sweep preserves previous output"),
		PreservedResult.ConvergedPointCount == 7
		&& PreservedResult.Points.empty());

	return true;
}

#endif