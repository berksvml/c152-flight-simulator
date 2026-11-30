#include "FlightDynamics/FixedThrottleFlightPathSolver.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace FixedThrottleFlightPathSolverInternal
{
	constexpr double SolverPi =
		3.14159265358979323846;

	constexpr double MinimumPositiveValue =
		1.0e-12;

	struct FFixedThrottleEvaluation
	{
		C152::FlightDynamics::FSteadyFlightTrimResult Result{};

		double NormalizedForceMagnitudeResidual =
			0.0;
	};

	bool IsAtmosphereValid(
		const C152::FlightDynamics::FAtmosphereState& Atmosphere)
	{
		return std::isfinite(Atmosphere.TemperatureKelvin)
			&& std::isfinite(Atmosphere.PressurePascals)
			&& std::isfinite(
				Atmosphere.DensityKilogramsPerCubicMeter)
			&& std::isfinite(
				Atmosphere.SpeedOfSoundMetersPerSecond)
			&& Atmosphere.TemperatureKelvin
				> MinimumPositiveValue
			&& Atmosphere.PressurePascals
				> MinimumPositiveValue
			&& Atmosphere.DensityKilogramsPerCubicMeter
				> MinimumPositiveValue
			&& Atmosphere.SpeedOfSoundMetersPerSecond
				> MinimumPositiveValue;
	}

	bool TryEvaluateAtAngleOfAttack(
		const C152::FlightDynamics::
		FAerodynamicModelConfiguration&
		AerodynamicConfiguration,
		const C152::FlightDynamics::FAerodynamicModel&
		AerodynamicModel,
		const C152::FlightDynamics::FPropulsionModel&
		PropulsionModel,
		const C152::FlightDynamics::FAircraftMassProperties&
		MassProperties,
		const C152::FlightDynamics::FAtmosphereState&
		Atmosphere,
		const C152::FlightDynamics::
		FFixedThrottleFlightPathRequest& Request,
		const double AngleOfAttackRadians,
		FFixedThrottleEvaluation& OutEvaluation)
	{
		using namespace C152::FlightDynamics;

		FSteadyFlightTrimResult Result{};

		Result.AngleOfAttackRadians =
			AngleOfAttackRadians;

		Result.Throttle =
			Request.FixedThrottle;

		const double CosineAlpha =
			std::cos(AngleOfAttackRadians);

		const double SineAlpha =
			std::sin(AngleOfAttackRadians);

		Result.AircraftState
			.VelocityBodyMetersPerSecond =
			FVector3{
				Request.TrueAirspeedMetersPerSecond
					* CosineAlpha,
				0.0,
				Request.TrueAirspeedMetersPerSecond
					* SineAlpha
		};

		// Wind is zero, so attitude does not affect this air-data
		// evaluation. Final attitude is assigned after force balance.
		Result.AircraftState.AttitudeBodyToNed =
			FQuaternion{
				1.0,
				0.0,
				0.0,
				0.0
		};

		if (!FAirDataModel::TryEvaluate(
			Result.AircraftState,
			Atmosphere,
			FVector3{},
			Result.AirData))
		{
			return false;
		}

		if (!PropulsionModel.TryEvaluate(
			Request.FixedThrottle,
			Atmosphere.DensityKilogramsPerCubicMeter,
			std::max(
				0.0,
				Result.AirData
				.RelativeVelocityBodyMetersPerSecond.X),
			Result.PropulsionLoads,
			Result.Propulsion))
		{
			return false;
		}

		const double AerodynamicPitchMomentScale =
			Result.AirData.DynamicPressurePascals
			* AerodynamicConfiguration
			.WingAreaSquareMeters
			* AerodynamicConfiguration
			.ReferenceChordMeters;

		if (!std::isfinite(AerodynamicPitchMomentScale)
			|| AerodynamicPitchMomentScale
			<= MinimumPositiveValue
			|| std::abs(
				AerodynamicConfiguration
				.PitchMomentPerElevatorRadian)
			<= MinimumPositiveValue)
		{
			return false;
		}

		const double PropulsionPitchMomentCoefficient =
			Result.PropulsionLoads
			.MomentBodyNewtonMeters.Y
			/ AerodynamicPitchMomentScale;

		const double ElevatorRadians =
			-(
				AerodynamicConfiguration
				.PitchMomentCoefficientAtZeroAlpha
				+ AerodynamicConfiguration
				.PitchMomentSlopePerRadian
				* AngleOfAttackRadians
				+ PropulsionPitchMomentCoefficient)
			/ AerodynamicConfiguration
			.PitchMomentPerElevatorRadian;

		if (!std::isfinite(ElevatorRadians)
			|| ElevatorRadians
			< Request.MinimumElevatorRadians
			|| ElevatorRadians
			> Request.MaximumElevatorRadians)
		{
			return false;
		}

		Result.ElevatorRadians =
			ElevatorRadians;

		Result.ControlSurfaceState.ElevatorRad =
			ElevatorRadians;

		Result.ControlSurfaceState.Throttle =
			Request.FixedThrottle;

		if (!AerodynamicModel.TryEvaluate(
			Result.AirData,
			FVector3{},
			Result.ControlSurfaceState,
			Result.AerodynamicLoads,
			Result.AerodynamicCoefficients))
		{
			return false;
		}

		const FVector3 AppliedForceBodyNewtons =
			Result.AerodynamicLoads.ForceBodyNewtons
			+ Result.PropulsionLoads.ForceBodyNewtons;

		const double AppliedForceMagnitudeNewtons =
			AppliedForceBodyNewtons.Norm();

		const double WeightNewtons =
			MassProperties.MassKilograms
			* Request
			.GravityAccelerationMetersPerSecondSquared;

		if (!std::isfinite(AppliedForceMagnitudeNewtons)
			|| AppliedForceMagnitudeNewtons
			<= MinimumPositiveValue
			|| !std::isfinite(WeightNewtons)
			|| WeightNewtons <= MinimumPositiveValue)
		{
			return false;
		}

		Result.PitchAttitudeRadians =
			std::atan2(
				AppliedForceBodyNewtons.X,
				-AppliedForceBodyNewtons.Z);

		Result.FlightPathAngleRadians =
			Result.PitchAttitudeRadians
			- AngleOfAttackRadians;

		if (!std::isfinite(
			Result.PitchAttitudeRadians)
			|| !std::isfinite(
				Result.FlightPathAngleRadians))
		{
			return false;
		}

		const double HalfPitchAttitude =
			0.5
			* Result.PitchAttitudeRadians;

		Result.AircraftState.AttitudeBodyToNed =
			FQuaternion{
				std::cos(HalfPitchAttitude),
				0.0,
				std::sin(HalfPitchAttitude),
				0.0
		};

		const FVector3 GravityForceNedNewtons{
			0.0,
			0.0,
			WeightNewtons
		};

		const FVector3 GravityForceBodyNewtons =
			Result.AircraftState.AttitudeBodyToNed
			.InverseRotateVector(
				GravityForceNedNewtons);

		Result.ResidualForceBodyNewtons =
			AppliedForceBodyNewtons
			+ GravityForceBodyNewtons;

		Result.ResidualPitchMomentNewtonMeters =
			Result.AerodynamicLoads
			.MomentBodyNewtonMeters.Y
			+ Result.PropulsionLoads
			.MomentBodyNewtonMeters.Y;

		const FVector3 NormalizedResidual{
			Result.ResidualForceBodyNewtons.X
				/ WeightNewtons,
			Result.ResidualForceBodyNewtons.Z
				/ WeightNewtons,
			Result.ResidualPitchMomentNewtonMeters
				/ AerodynamicPitchMomentScale
		};

		Result.NormalizedResidual =
			NormalizedResidual.Norm();

		const double NormalizedForceMagnitudeResidual =
			(AppliedForceMagnitudeNewtons
				- WeightNewtons)
			/ WeightNewtons;

		if (!std::isfinite(Result.NormalizedResidual)
			|| !std::isfinite(
				NormalizedForceMagnitudeResidual))
		{
			return false;
		}

		OutEvaluation.Result =
			Result;

		OutEvaluation.NormalizedForceMagnitudeResidual =
			NormalizedForceMagnitudeResidual;

		return true;
	}
}

namespace C152::FlightDynamics
{
	bool FFixedThrottleFlightPathRequest::IsValid() const
	{
		const bool bValuesAreFinite =
			std::isfinite(TrueAirspeedMetersPerSecond)
			&& std::isfinite(FixedThrottle)
			&& std::isfinite(
				GravityAccelerationMetersPerSecondSquared)
			&& std::isfinite(MinimumAngleOfAttackRadians)
			&& std::isfinite(MaximumAngleOfAttackRadians)
			&& std::isfinite(MinimumElevatorRadians)
			&& std::isfinite(MaximumElevatorRadians)
			&& std::isfinite(
				MinimumFlightPathAngleRadians)
			&& std::isfinite(
				MaximumFlightPathAngleRadians)
			&& std::isfinite(
				InitialAngleOfAttackRadians);

		if (!bValuesAreFinite)
		{
			return false;
		}

		const double HalfPiRadians =
			0.5
			* FixedThrottleFlightPathSolverInternal::
			SolverPi;

		return TrueAirspeedMetersPerSecond
			>= FAirDataModel::
			MinimumFlowAngleAirspeedMetersPerSecond
			&& FixedThrottle >= 0.0
			&& FixedThrottle <= 1.0
			&& GravityAccelerationMetersPerSecondSquared
			> FixedThrottleFlightPathSolverInternal::
			MinimumPositiveValue
			&& MinimumAngleOfAttackRadians
			< MaximumAngleOfAttackRadians
			&& MinimumAngleOfAttackRadians > -HalfPiRadians
			&& MaximumAngleOfAttackRadians < HalfPiRadians
			&& MinimumElevatorRadians
			< MaximumElevatorRadians
			&& MinimumFlightPathAngleRadians
			< MaximumFlightPathAngleRadians
			&& MinimumFlightPathAngleRadians > -HalfPiRadians
			&& MaximumFlightPathAngleRadians < HalfPiRadians
			&& InitialAngleOfAttackRadians
			>= MinimumAngleOfAttackRadians
			&& InitialAngleOfAttackRadians
			<= MaximumAngleOfAttackRadians;
	}

	bool FFixedThrottleFlightPathSolverSettings::
		IsValid() const
	{
		return BracketScanIntervalCount > 1
			&& MaximumBisectionIterations > 0
			&& std::isfinite(
				NormalizedForceTolerance)
			&& NormalizedForceTolerance
			> FixedThrottleFlightPathSolverInternal::
			MinimumPositiveValue;
	}

	bool FFixedThrottleFlightPathSolver::TrySolve(
		const FAerodynamicModelConfiguration&
		AerodynamicConfiguration,
		const FPropulsionModelConfiguration&
		PropulsionConfiguration,
		const FAircraftMassProperties& MassProperties,
		const FAtmosphereState& Atmosphere,
		const FFixedThrottleFlightPathRequest& Request,
		FSteadyFlightTrimResult& OutResult)
	{
		return TrySolve(
			AerodynamicConfiguration,
			PropulsionConfiguration,
			MassProperties,
			Atmosphere,
			Request,
			FFixedThrottleFlightPathSolverSettings{},
			OutResult);
	}

	bool FFixedThrottleFlightPathSolver::TrySolve(
		const FAerodynamicModelConfiguration&
		AerodynamicConfiguration,
		const FPropulsionModelConfiguration&
		PropulsionConfiguration,
		const FAircraftMassProperties& MassProperties,
		const FAtmosphereState& Atmosphere,
		const FFixedThrottleFlightPathRequest& Request,
		const FFixedThrottleFlightPathSolverSettings&
		Settings,
		FSteadyFlightTrimResult& OutResult)
	{
		using namespace
			FixedThrottleFlightPathSolverInternal;

		if (!AerodynamicConfiguration.IsValid()
			|| !PropulsionConfiguration.IsValid()
			|| !MassProperties.IsValid()
			|| !IsAtmosphereValid(Atmosphere)
			|| !Request.IsValid()
			|| !Settings.IsValid()
			|| std::abs(
				AerodynamicConfiguration
				.PitchMomentPerElevatorRadian)
			<= MinimumPositiveValue)
		{
			return false;
		}

		FAerodynamicModel AerodynamicModel;

		if (!AerodynamicModel.SetConfiguration(
			AerodynamicConfiguration))
		{
			return false;
		}

		FPropulsionModel PropulsionModel;

		if (!PropulsionModel.SetConfiguration(
			PropulsionConfiguration))
		{
			return false;
		}

		bool bPreviousEvaluationAvailable = false;

		double PreviousAngleOfAttackRadians =
			0.0;

		FFixedThrottleEvaluation PreviousEvaluation{};

		bool bBracketFound = false;

		double LowerAngleOfAttackRadians =
			0.0;

		double UpperAngleOfAttackRadians =
			0.0;

		FFixedThrottleEvaluation LowerEvaluation{};
		FFixedThrottleEvaluation UpperEvaluation{};

		double BestBracketDistance =
			std::numeric_limits<double>::infinity();

		for (int ScanIndex = 0;
			ScanIndex
			<= Settings.BracketScanIntervalCount;
			++ScanIndex)
		{
			const double ScanFraction =
				static_cast<double>(ScanIndex)
				/ static_cast<double>(
					Settings.BracketScanIntervalCount);

			const double AngleOfAttackRadians =
				Request.MinimumAngleOfAttackRadians
				+ ScanFraction
				* (Request.MaximumAngleOfAttackRadians
					- Request
					.MinimumAngleOfAttackRadians);

			FFixedThrottleEvaluation Evaluation{};

			if (!TryEvaluateAtAngleOfAttack(
				AerodynamicConfiguration,
				AerodynamicModel,
				PropulsionModel,
				MassProperties,
				Atmosphere,
				Request,
				AngleOfAttackRadians,
				Evaluation))
			{
				bPreviousEvaluationAvailable =
					false;

				continue;
			}

			const double Residual =
				Evaluation
				.NormalizedForceMagnitudeResidual;

			if (std::abs(Residual)
				<= Settings.NormalizedForceTolerance)
			{
				const double CandidateDistance =
					std::abs(
						AngleOfAttackRadians
						- Request
						.InitialAngleOfAttackRadians);

				if (CandidateDistance
					< BestBracketDistance)
				{
					LowerAngleOfAttackRadians =
						AngleOfAttackRadians;

					UpperAngleOfAttackRadians =
						AngleOfAttackRadians;

					LowerEvaluation =
						Evaluation;

					UpperEvaluation =
						Evaluation;

					BestBracketDistance =
						CandidateDistance;

					bBracketFound =
						true;
				}
			}
			else if (bPreviousEvaluationAvailable)
			{
				const double PreviousResidual =
					PreviousEvaluation
					.NormalizedForceMagnitudeResidual;

				const bool bSignChanged =
					(PreviousResidual < 0.0
						&& Residual > 0.0)
					|| (PreviousResidual > 0.0
						&& Residual < 0.0);

				if (bSignChanged)
				{
					const double BracketMidpoint =
						0.5
						* (PreviousAngleOfAttackRadians
							+ AngleOfAttackRadians);

					const double CandidateDistance =
						std::abs(
							BracketMidpoint
							- Request
							.InitialAngleOfAttackRadians);

					if (CandidateDistance
						< BestBracketDistance)
					{
						LowerAngleOfAttackRadians =
							PreviousAngleOfAttackRadians;

						UpperAngleOfAttackRadians =
							AngleOfAttackRadians;

						LowerEvaluation =
							PreviousEvaluation;

						UpperEvaluation =
							Evaluation;

						BestBracketDistance =
							CandidateDistance;

						bBracketFound =
							true;
					}
				}
			}

			PreviousAngleOfAttackRadians =
				AngleOfAttackRadians;

			PreviousEvaluation =
				Evaluation;

			bPreviousEvaluationAvailable =
				true;
		}

		if (!bBracketFound)
		{
			return false;
		}

		FFixedThrottleEvaluation FinalEvaluation =
			std::abs(
				LowerEvaluation
				.NormalizedForceMagnitudeResidual)
			<= std::abs(
				UpperEvaluation
				.NormalizedForceMagnitudeResidual)
			? LowerEvaluation
			: UpperEvaluation;

		int IterationCount = 0;

		if (LowerAngleOfAttackRadians
			!= UpperAngleOfAttackRadians)
		{
			double LowerResidual =
				LowerEvaluation
				.NormalizedForceMagnitudeResidual;

			for (int Iteration = 0;
				Iteration
				< Settings.MaximumBisectionIterations;
				++Iteration)
			{
				const double MidpointAngleOfAttackRadians =
					0.5
					* (LowerAngleOfAttackRadians
						+ UpperAngleOfAttackRadians);

				FFixedThrottleEvaluation
					MidpointEvaluation{};

				if (!TryEvaluateAtAngleOfAttack(
					AerodynamicConfiguration,
					AerodynamicModel,
					PropulsionModel,
					MassProperties,
					Atmosphere,
					Request,
					MidpointAngleOfAttackRadians,
					MidpointEvaluation))
				{
					return false;
				}

				IterationCount =
					Iteration + 1;

				if (std::abs(
					MidpointEvaluation
					.NormalizedForceMagnitudeResidual)
					< std::abs(
						FinalEvaluation
						.NormalizedForceMagnitudeResidual))
				{
					FinalEvaluation =
						MidpointEvaluation;
				}

				const double MidpointResidual =
					MidpointEvaluation
					.NormalizedForceMagnitudeResidual;

				if (std::abs(MidpointResidual)
					<= Settings.NormalizedForceTolerance)
				{
					FinalEvaluation =
						MidpointEvaluation;

					break;
				}

				const bool bRootInLowerHalf =
					(LowerResidual < 0.0
						&& MidpointResidual > 0.0)
					|| (LowerResidual > 0.0
						&& MidpointResidual < 0.0);

				if (bRootInLowerHalf)
				{
					UpperAngleOfAttackRadians =
						MidpointAngleOfAttackRadians;

					UpperEvaluation =
						MidpointEvaluation;
				}
				else
				{
					LowerAngleOfAttackRadians =
						MidpointAngleOfAttackRadians;

					LowerEvaluation =
						MidpointEvaluation;

					LowerResidual =
						MidpointResidual;
				}
			}
		}

		if (std::abs(
			FinalEvaluation
			.NormalizedForceMagnitudeResidual)
						> Settings.NormalizedForceTolerance
			|| FinalEvaluation.Result
			.FlightPathAngleRadians
			< Request.MinimumFlightPathAngleRadians
			|| FinalEvaluation.Result
			.FlightPathAngleRadians
			> Request.MaximumFlightPathAngleRadians)
		{
			return false;
		}

		FinalEvaluation.Result.IterationCount =
			IterationCount;

		OutResult =
			FinalEvaluation.Result;

		return true;
	}
}