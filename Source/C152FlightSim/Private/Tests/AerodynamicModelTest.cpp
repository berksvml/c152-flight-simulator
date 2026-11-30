#if WITH_DEV_AUTOMATION_TESTS

#include "FlightDynamics/AerodynamicModel.h"
#include "Misc/AutomationTest.h"

#include <cmath>

namespace AerodynamicModelTestData
{
	bool IsAerodynamicModelValueNear(
		const double Actual,
		const double Expected,
		const double Tolerance = 1.0e-9)
	{
		return std::abs(Actual - Expected)
			<= Tolerance;
	}

	C152::FlightDynamics::FAerodynamicModelConfiguration
		CreateTestConfiguration()
	{
		using namespace C152::FlightDynamics;

		FAerodynamicModelConfiguration Configuration{};

		Configuration.WingAreaSquareMeters =
			10.0;

		Configuration.ReferenceChordMeters =
			2.0;

		Configuration.ReferenceSpanMeters =
			8.0;

		Configuration.LiftCoefficientAtZeroAlpha =
			0.4;

		Configuration.LiftCurveSlopePerRadian =
			4.0;

		Configuration.LiftCoefficientPerElevatorRadian =
			1.0;

		Configuration.ZeroLiftDragCoefficient =
			0.02;

		Configuration.InducedDragFactor =
			0.1;

		Configuration.PitchMomentCoefficientAtZeroAlpha =
			0.05;

		Configuration.PitchMomentSlopePerRadian =
			-1.0;

		Configuration.PitchDampingDerivative =
			-10.0;

		Configuration.PitchMomentPerElevatorRadian =
			0.5;

		Configuration.SideForceSlopePerSideslipRadian =
			-0.4;

		Configuration.SideForceRollRateDerivative =
			-0.1;

		Configuration.SideForceYawRateDerivative =
			0.2;

		Configuration.SideForcePerAileronRadian =
			0.05;

		Configuration.SideForcePerRudderRadian =
			-0.3;

		Configuration.RollMomentSlopePerSideslipRadian =
			-0.1;

		Configuration.RollDampingDerivative =
			-0.5;

		Configuration.RollYawRateDerivative =
			0.2;

		Configuration.RollMomentPerAileronRadian =
			0.25;

		Configuration.RollMomentPerRudderRadian =
			0.1;

		Configuration.YawMomentSlopePerSideslipRadian =
			0.2;

		Configuration.YawRollRateDerivative =
			-0.1;

		Configuration.YawDampingDerivative =
			-0.4;

		Configuration.YawMomentPerAileronRadian =
			-0.05;

		Configuration.YawMomentPerRudderRadian =
			0.3;

		return Configuration;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FAerodynamicConfigurationTest,
	"C152FlightSim.FlightDynamics."
	"Aerodynamics.Configuration",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FAerodynamicConfigurationTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FAerodynamicModel Model;

	const FAerodynamicModelConfiguration
		InvalidConfiguration{};

	TestFalse(
		TEXT("Default aerodynamic configuration is rejected"),
		Model.SetConfiguration(InvalidConfiguration));

	TestFalse(
		TEXT("Model remains unconfigured after invalid input"),
		Model.IsConfigured());

	const FAerodynamicModelConfiguration
		ValidConfiguration =
		AerodynamicModelTestData::
		CreateTestConfiguration();

	TestTrue(
		TEXT("Valid aerodynamic configuration is accepted"),
		Model.SetConfiguration(ValidConfiguration));

	TestTrue(
		TEXT("Model reports configured state"),
		Model.IsConfigured());

	Model.ClearConfiguration();

	TestFalse(
		TEXT("Clear removes aerodynamic configuration"),
		Model.IsConfigured());

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FAerodynamicLongitudinalLoadsTest,
	"C152FlightSim.FlightDynamics."
	"Aerodynamics.LongitudinalLoads",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FAerodynamicLongitudinalLoadsTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FAerodynamicModel Model;

	const FAerodynamicModelConfiguration Configuration =
		AerodynamicModelTestData::
		CreateTestConfiguration();

	TestTrue(
		TEXT("Test configuration is accepted"),
		Model.SetConfiguration(Configuration));

	FAirData AirData{};

	AirData.TrueAirspeedMetersPerSecond =
		20.0;

	AirData.DynamicPressurePascals =
		100.0;

	AirData.AngleOfAttackRadians =
		0.0;

	FControlSurfaceState ControlSurfaceState{};

	ControlSurfaceState.ElevatorRad =
		0.1;

	const FVector3 AngularRateBody{};

	FBodyForcesAndMoments Loads{};
	FAerodynamicCoefficients Coefficients{};

	TestTrue(
		TEXT("Longitudinal aerodynamic evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			ControlSurfaceState,
			Loads,
			Coefficients));

	TestTrue(
		TEXT("Lift coefficient is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.LiftCoefficient,
			0.5));

	TestTrue(
		TEXT("Drag coefficient is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.DragCoefficient,
			0.045));

	TestTrue(
		TEXT("Pitch moment coefficient is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.PitchMomentCoefficient,
			0.1));

	TestTrue(
		TEXT("Body X contains negative drag"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Loads.ForceBodyNewtons.X,
			-45.0));

	TestTrue(
		TEXT("Body Z contains upward lift"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Loads.ForceBodyNewtons.Z,
			-500.0));

	TestTrue(
		TEXT("Pitching moment is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Loads.MomentBodyNewtonMeters.Y,
			200.0));

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FAerodynamicPitchDampingTest,
	"C152FlightSim.FlightDynamics."
	"Aerodynamics.AngleOfAttackAndPitchDamping",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FAerodynamicPitchDampingTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FAerodynamicModel Model;

	TestTrue(
		TEXT("Test configuration is accepted"),
		Model.SetConfiguration(
			AerodynamicModelTestData::
			CreateTestConfiguration()));

	FAirData AirData{};

	AirData.TrueAirspeedMetersPerSecond =
		20.0;

	AirData.DynamicPressurePascals =
		100.0;

	AirData.AngleOfAttackRadians =
		0.1;

	const FVector3 AngularRateBody{
		0.0,
		0.2,
		0.0
	};

	const FControlSurfaceState ControlSurfaceState{};

	FBodyForcesAndMoments Loads{};
	FAerodynamicCoefficients Coefficients{};

	TestTrue(
		TEXT("Aerodynamic evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			ControlSurfaceState,
			Loads,
			Coefficients));

	const double ExpectedLiftCoefficient =
		0.8;

	const double ExpectedDragCoefficient =
		0.084;

	// q_hat = q * c / (2V) = 0.01
	const double ExpectedPitchMomentCoefficient =
		-0.15;

	const double ExpectedLiftNewtons =
		800.0;

	const double ExpectedDragNewtons =
		84.0;

	const double ExpectedBodyXNewtons =
		-ExpectedDragNewtons * std::cos(0.1)
		+ ExpectedLiftNewtons * std::sin(0.1);

	const double ExpectedBodyZNewtons =
		-ExpectedDragNewtons * std::sin(0.1)
		- ExpectedLiftNewtons * std::cos(0.1);

	TestTrue(
		TEXT("Angle of attack changes lift coefficient"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.LiftCoefficient,
			ExpectedLiftCoefficient));

	TestTrue(
		TEXT("Quadratic drag polar is applied"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.DragCoefficient,
			ExpectedDragCoefficient));

	TestTrue(
		TEXT("Pitch-rate damping is applied"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.PitchMomentCoefficient,
			ExpectedPitchMomentCoefficient));

	TestTrue(
		TEXT("Lift and drag rotate into body X"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Loads.ForceBodyNewtons.X,
			ExpectedBodyXNewtons));

	TestTrue(
		TEXT("Lift and drag rotate into body Z"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Loads.ForceBodyNewtons.Z,
			ExpectedBodyZNewtons));

	TestTrue(
		TEXT("Pitch damping produces expected moment"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Loads.MomentBodyNewtonMeters.Y,
			-300.0));

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FAerodynamicLateralDirectionalLoadsTest,
	"C152FlightSim.FlightDynamics."
	"Aerodynamics.LateralDirectionalLoads",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FAerodynamicLateralDirectionalLoadsTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FAerodynamicModel Model;

	TestTrue(
		TEXT("Test configuration is accepted"),
		Model.SetConfiguration(
			AerodynamicModelTestData::
			CreateTestConfiguration()));

	FAirData AirData{};

	AirData.TrueAirspeedMetersPerSecond =
		20.0;

	AirData.DynamicPressurePascals =
		100.0;

	AirData.SideslipAngleRadians =
		0.1;

	// With b = 8 m and V = 20 m/s:
	// p_hat = 0.5 * 8 / (2 * 20) = 0.1
	// r_hat = -0.25 * 8 / (2 * 20) = -0.05
	const FVector3 AngularRateBody{
		0.5,
		0.0,
		-0.25
	};

	FControlSurfaceState ControlSurfaceState{};

	ControlSurfaceState.AileronRad =
		0.2;

	ControlSurfaceState.RudderRad =
		-0.1;

	FBodyForcesAndMoments Loads{};
	FAerodynamicCoefficients Coefficients{};

	TestTrue(
		TEXT(
			"Lateral-directional aerodynamic evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			ControlSurfaceState,
			Loads,
			Coefficients));

	const double ExpectedSideForceCoefficient =
		-0.02;

	const double ExpectedRollMomentCoefficient =
		-0.03;

	const double ExpectedYawMomentCoefficient =
		-0.01;

	TestTrue(
		TEXT("Side-force coefficient is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.SideForceCoefficient,
			ExpectedSideForceCoefficient));

	TestTrue(
		TEXT("Roll-moment coefficient is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.RollMomentCoefficient,
			ExpectedRollMomentCoefficient));

	TestTrue(
		TEXT("Yaw-moment coefficient is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.YawMomentCoefficient,
			ExpectedYawMomentCoefficient));

	// qS = 100 Pa * 10 m^2 = 1000 N.
	TestTrue(
		TEXT("Body side force is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Loads.ForceBodyNewtons.Y,
			-20.0));

	// qSb * Cl = 1000 * 8 * -0.03.
	TestTrue(
		TEXT("Rolling moment is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Loads.MomentBodyNewtonMeters.X,
			-240.0));

	// qSb * Cn = 1000 * 8 * -0.01.
	TestTrue(
		TEXT("Yawing moment is correct"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Loads.MomentBodyNewtonMeters.Z,
			-80.0));

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FAerodynamicNonlinearStallTest,
	"C152FlightSim.FlightDynamics."
	"Aerodynamics.NonlinearStall",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FAerodynamicNonlinearStallTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FAerodynamicModelConfiguration Configuration =
		AerodynamicModelTestData::
		CreateTestConfiguration();

	Configuration.bEnableNonlinearLift = true;
	Configuration.MaximumLiftCoefficient = 1.4;
	Configuration.StallTransitionWidthRadians = 0.05;
	Configuration.PostStallLiftSlopePerRadian = -1.0;

	FAerodynamicModel Model;

	TestTrue(
		TEXT("Nonlinear aerodynamic configuration is accepted"),
		Model.SetConfiguration(Configuration));

	FAirData AirData{};

	AirData.TrueAirspeedMetersPerSecond = 20.0;
	AirData.DynamicPressurePascals = 100.0;

	const FVector3 AngularRateBody{};
	const FControlSurfaceState ControlSurfaceState{};

	FBodyForcesAndMoments Loads{};
	FAerodynamicCoefficients Coefficients{};

	const double PositiveStallAngleRadians =
		(Configuration.MaximumLiftCoefficient
			- Configuration.LiftCoefficientAtZeroAlpha)
		/ Configuration.LiftCurveSlopePerRadian;

	AirData.AngleOfAttackRadians =
		PositiveStallAngleRadians;

	TestTrue(
		TEXT("Positive stall-point evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			ControlSurfaceState,
			Loads,
			Coefficients));

	TestTrue(
		TEXT("Positive stall point reaches maximum lift"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.LiftCoefficient,
			Configuration.MaximumLiftCoefficient));

	const double PositivePostStallAngleRadians =
		PositiveStallAngleRadians + 0.20;

	AirData.AngleOfAttackRadians =
		PositivePostStallAngleRadians;

	TestTrue(
		TEXT("Positive post-stall evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			ControlSurfaceState,
			Loads,
			Coefficients));

	TestTrue(
		TEXT("Lift decreases after positive stall"),
		Coefficients.LiftCoefficient
		< Configuration.MaximumLiftCoefficient
		&& Coefficients.LiftCoefficient > 0.0);

	const double NegativeStallAngleRadians =
		(-Configuration.MaximumLiftCoefficient
			- Configuration.LiftCoefficientAtZeroAlpha)
		/ Configuration.LiftCurveSlopePerRadian;

	AirData.AngleOfAttackRadians =
		NegativeStallAngleRadians;

	TestTrue(
		TEXT("Negative stall-point evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			ControlSurfaceState,
			Loads,
			Coefficients));

	TestTrue(
		TEXT("Negative stall point reaches minimum lift"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.LiftCoefficient,
			-Configuration.MaximumLiftCoefficient));

	AirData.AngleOfAttackRadians =
		NegativeStallAngleRadians - 0.20;

	TestTrue(
		TEXT("Negative post-stall evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			ControlSurfaceState,
			Loads,
			Coefficients));

	TestTrue(
		TEXT("Negative lift magnitude decreases after stall"),
		Coefficients.LiftCoefficient
			> -Configuration.MaximumLiftCoefficient
		&& Coefficients.LiftCoefficient < 0.0);

	return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FAerodynamicPostStallDragTest,
	"C152FlightSim.FlightDynamics."
	"Aerodynamics.PostStallDrag",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FAerodynamicPostStallDragTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FAerodynamicModelConfiguration Configuration =
		AerodynamicModelTestData::
		CreateTestConfiguration();

	Configuration.bEnableNonlinearLift = true;
	Configuration.MaximumLiftCoefficient = 1.4;
	Configuration.StallTransitionWidthRadians = 0.05;
	Configuration.PostStallLiftSlopePerRadian = -1.0;

	Configuration.bEnablePostStallDrag = true;
	Configuration.MaximumPostStallDragCoefficientIncrement =
		1.0;

	FAerodynamicModel Model;

	TestTrue(
		TEXT("Post-stall drag configuration is accepted"),
		Model.SetConfiguration(Configuration));

	FAirData AirData{};
	AirData.TrueAirspeedMetersPerSecond = 20.0;
	AirData.DynamicPressurePascals = 100.0;

	const FVector3 AngularRateBody{};
	const FControlSurfaceState ControlSurfaceState{};

	FBodyForcesAndMoments Loads{};
	FAerodynamicCoefficients Coefficients{};

	const double ZeroLiftAngleRadians =
		-Configuration.LiftCoefficientAtZeroAlpha
		/ Configuration.LiftCurveSlopePerRadian;

	const double StallAngleRadians =
		ZeroLiftAngleRadians
		+ Configuration.MaximumLiftCoefficient
		/ Configuration.LiftCurveSlopePerRadian;

	AirData.AngleOfAttackRadians =
		StallAngleRadians;

	TestTrue(
		TEXT("Stall-point drag evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			ControlSurfaceState,
			Loads,
			Coefficients));

	const double StallDragCoefficient =
		Coefficients.DragCoefficient;

	const double ExpectedStallDragCoefficient =
		Configuration.ZeroLiftDragCoefficient
		+ Configuration.InducedDragFactor
		* Coefficients.LiftCoefficient
		* Coefficients.LiftCoefficient;

	TestTrue(
		TEXT("No additional drag is applied at the stall boundary"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			StallDragCoefficient,
			ExpectedStallDragCoefficient));

	AirData.AngleOfAttackRadians =
		ZeroLiftAngleRadians
		+ 0.5 * std::acos(-1.0);

	TestTrue(
		TEXT("Broadside drag evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			ControlSurfaceState,
			Loads,
			Coefficients));

	const double BroadsideBaselineDragCoefficient =
		Configuration.ZeroLiftDragCoefficient
		+ Configuration.InducedDragFactor
		* Coefficients.LiftCoefficient
		* Coefficients.LiftCoefficient;

	TestTrue(
		TEXT("Broadside incidence reaches maximum drag increment"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			Coefficients.DragCoefficient
			- BroadsideBaselineDragCoefficient,
			Configuration
			.MaximumPostStallDragCoefficientIncrement));

	TestTrue(
		TEXT("Broadside drag exceeds stall-boundary drag"),
		Coefficients.DragCoefficient
		> StallDragCoefficient);

	FAerodynamicModelConfiguration InvalidConfiguration =
		Configuration;

	InvalidConfiguration.bEnableNonlinearLift = false;

	TestFalse(
		TEXT("Post-stall drag requires nonlinear lift"),
		InvalidConfiguration.IsValid());

	InvalidConfiguration = Configuration;

	InvalidConfiguration
		.MaximumPostStallDragCoefficientIncrement =
		0.0;

	TestFalse(
		TEXT("Enabled post-stall drag requires a positive increment"),
		InvalidConfiguration.IsValid());

	return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FAerodynamicPowerDependentDragTest,
	"C152FlightSim.FlightDynamics."
	"Aerodynamics.PowerDependentDrag",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FAerodynamicPowerDependentDragTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FAerodynamicModelConfiguration Configuration =
		AerodynamicModelTestData::
		CreateTestConfiguration();

	Configuration.PowerOffDragCoefficientIncrement =
		0.03;

	FAerodynamicModel Model;

	TestTrue(
		TEXT("Power-dependent drag configuration is accepted"),
		Model.SetConfiguration(Configuration));

	FAirData AirData{};

	AirData.TrueAirspeedMetersPerSecond =
		20.0;

	AirData.DynamicPressurePascals =
		100.0;

	AirData.AngleOfAttackRadians =
		0.0;

	const FVector3 AngularRateBody{};

	FControlSurfaceState PowerOffControls{};
	PowerOffControls.Throttle = 0.0;

	FBodyForcesAndMoments PowerOffLoads{};
	FAerodynamicCoefficients PowerOffCoefficients{};

	TestTrue(
		TEXT("Power-off aerodynamic evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			PowerOffControls,
			PowerOffLoads,
			PowerOffCoefficients));

	FControlSurfaceState PoweredControls{};
	PoweredControls.Throttle = 1.0;

	FBodyForcesAndMoments PoweredLoads{};
	FAerodynamicCoefficients PoweredCoefficients{};

	TestTrue(
		TEXT("Powered aerodynamic evaluation succeeds"),
		Model.TryEvaluate(
			AirData,
			AngularRateBody,
			PoweredControls,
			PoweredLoads,
			PoweredCoefficients));

	TestTrue(
		TEXT("Powered drag excludes the power-off increment"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			PoweredCoefficients.DragCoefficient,
			0.036));

	TestTrue(
		TEXT("Power-off drag includes the configured increment"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			PowerOffCoefficients.DragCoefficient,
			0.066));

	TestTrue(
		TEXT("Power state does not change lift coefficient"),
		AerodynamicModelTestData::
		IsAerodynamicModelValueNear(
			PowerOffCoefficients.LiftCoefficient,
			PoweredCoefficients.LiftCoefficient));

	TestTrue(
		TEXT("Power-off drag exceeds powered drag"),
		PowerOffCoefficients.DragCoefficient
		> PoweredCoefficients.DragCoefficient);

		FAerodynamicModelConfiguration InvalidConfiguration =
			Configuration;

		InvalidConfiguration.PowerOffDragCoefficientIncrement =
			-0.01;

		TestFalse(
			TEXT("Negative power-off drag increment is rejected"),
			InvalidConfiguration.IsValid());

		FControlSurfaceState InvalidControls =
			PoweredControls;

		InvalidControls.Throttle =
			1.01;

		FBodyForcesAndMoments PreservedLoads{};
		PreservedLoads.ForceBodyNewtons.X = 123.0;

		FAerodynamicCoefficients PreservedCoefficients{};
		PreservedCoefficients.DragCoefficient = 456.0;

		TestFalse(
			TEXT("Out-of-range aerodynamic throttle is rejected"),
			Model.TryEvaluate(
				AirData,
				AngularRateBody,
				InvalidControls,
				PreservedLoads,
				PreservedCoefficients));

		TestTrue(
			TEXT("Rejected throttle preserves output arguments"),
			PreservedLoads.ForceBodyNewtons.X == 123.0
			&& PreservedCoefficients.DragCoefficient == 456.0);

		return true;
}
#endif