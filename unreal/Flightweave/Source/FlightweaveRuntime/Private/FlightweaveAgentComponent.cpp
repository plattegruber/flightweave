// NEVER COMPILED AGAINST UNREAL. See unreal/README.md.
#include "FlightweaveAgentComponent.h"

#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "FlightweaveSubsystem.h"
#include "GameFramework/Actor.h"

THIRD_PARTY_INCLUDES_START
#include "FlightweavePilot.h"
#include "FlightweaveUnits.h"
THIRD_PARTY_INCLUDES_END

#if FLIGHTWEAVE_WITH_JETSELECT
#include "JetselectFlightComputerComponent.h"
#endif

namespace fwu = flightweave_unreal;

UFlightweaveAgentComponent::UFlightweaveAgentComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	// The pilot must have its order before physics uses it. The subsystem decided at the end
	// of the previous frame (see UFlightweaveSubsystem::Tick for the order within a frame).
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

void UFlightweaveAgentComponent::BeginPlay()
{
	Super::BeginPlay();
	if (UFlightweaveSubsystem* Flightweave = Subsystem())
	{
		Flightweave->Register(this);
	}
}

void UFlightweaveAgentComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	if (UFlightweaveSubsystem* Flightweave = Subsystem())
	{
		Flightweave->Unregister(this);
	}
	Super::EndPlay(EndPlayReason);
}

UPrimitiveComponent* UFlightweaveAgentComponent::Body() const
{
	const AActor* Owner = GetOwner();
	return Owner ? Cast<UPrimitiveComponent>(Owner->GetRootComponent()) : nullptr;
}

UFlightweaveSubsystem* UFlightweaveAgentComponent::Subsystem() const
{
	const UWorld* World = GetWorld();
	return World ? World->GetSubsystem<UFlightweaveSubsystem>() : nullptr;
}

// One agent of the snapshot, from realised state only: what the body is doing now, never what
// it was told to do.
bool UFlightweaveAgentComponent::FillAgent(flightweave::Agent& OutAgent) const
{
	const UPrimitiveComponent* Root = Body();
	const UFlightweaveSubsystem* Flightweave = Subsystem();
	if (!Root || !Flightweave || AgentId < 0)
	{
		return false;
	}
	const fwu::WorldFrame& Frame = Flightweave->GetFrame();

	OutAgent = flightweave::Agent{};
	OutAgent.id = static_cast<flightweave::Id>(AgentId);
	OutAgent.group = GroupId >= 0 ? static_cast<flightweave::Id>(GroupId) : flightweave::no_id;
	OutAgent.state = bIndependentlyFlown && Root->IsSimulatingPhysics()
		? flightweave::FlightState::Active
		: flightweave::FlightState::Uncontrolled;
	// The actor's origin is the body origin. GetPhysicsLinearVelocity is the velocity of the
	// centre of mass, so ask for the velocity at the origin instead.
	fwu::set_pose(OutAgent, Frame,
		Root->GetComponentLocation(),
		Root->GetPhysicsLinearVelocityAtPoint(Root->GetComponentLocation()),
		Root->GetComponentQuat(),
		Root->GetPhysicsAngularVelocityInRadians());
	OutAgent.proxy.radius = fwu::metres(Radius);
	OutAgent.ability.max_speed = fwu::metres(MaxSpeed);
	OutAgent.ability.max_acceleration = fwu::metres(MaxAcceleration);
	OutAgent.ability.max_braking = fwu::metres(MaxBraking);
	OutAgent.ability.response_time = ResponseTime;
	OutAgent.has_slot = bHasSlot;
	OutAgent.slot = fwu::metres(Slot);

	if (bHasOrder && CoordinationPeriod > 0 && SecondsSinceOrder > 0)
	{
		// Achieved acceleration averaged since the last order, as the snapshot wants it.
		const FVector Achieved = (Root->GetPhysicsLinearVelocityAtPoint(Root->GetComponentLocation()) - VelocityAtOrder) / SecondsSinceOrder;
		OutAgent.feedback.has_achieved_acceleration = true;
		OutAgent.feedback.achieved_acceleration = fwu::metres(Achieved);
		OutAgent.feedback.status = bSaturated ? flightweave::PilotStatus::Saturated : flightweave::PilotStatus::Tracking;
	}
	return true;
}

void UFlightweaveAgentComponent::ReceiveOrder(const flightweave::Guidance& NewOrder, double NewCoordinationPeriod)
{
	Order = NewOrder;
	bHasOrder = true;
	CoordinationPeriod = NewCoordinationPeriod;
	SecondsSinceOrder = 0;
	bSaturated = false;
	if (const UPrimitiveComponent* Root = Body())
	{
		VelocityAtOrder = Root->GetPhysicsLinearVelocityAtPoint(Root->GetComponentLocation());
	}
}

// Every frame, not every coordination tick: the order is a motion, and the pilot follows it.
// Without a newer order this walks into the order's expiry branch by itself, which is the
// braking flightweave certified when it issued the order.
void UFlightweaveAgentComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	PilotOrder = FFlightweavePilotOrder();
	const UFlightweaveSubsystem* Flightweave = Subsystem();
	const UPrimitiveComponent* Root = Body();
	if (!bHasOrder || !Flightweave || !Root)
	{
		return;
	}

	const fwu::PilotOrder<FVector> Now = fwu::pilot_order<FVector>(Flightweave->GetFrame(), Order, CoordinationPeriod, SecondsSinceOrder);
	SecondsSinceOrder += DeltaTime;

	PilotOrder.bControlled = Now.mode != fwu::PilotMode::Release;
	PilotOrder.bThrust = Now.mode == fwu::PilotMode::Velocity || Now.mode == fwu::PilotMode::Station;
	PilotOrder.bStation = Now.mode == fwu::PilotMode::Station;
	PilotOrder.Velocity = Now.velocity;
	PilotOrder.Acceleration = Now.acceleration;
	PilotOrder.Location = Now.location;
	PilotOrder.MaxAcceleration = Now.max_acceleration;
	PilotOrder.bExpired = Now.expired;
	const FVector ControlPointLocation = Root->GetComponentTransform().TransformPositionNoScale(Now.control_point);
	PilotOrder.TrackingVelocity = fwu::tracking_velocity(Now, ControlPointLocation);

#if FLIGHTWEAVE_WITH_JETSELECT
	// jetselect's component takes a world velocity in cm/s. It has no acceleration limit of
	// its own; the demand stays near MaxAcceleration only because the reference velocity
	// handed over here never changes faster than that. Attitude is left to the game.
	if (bDriveJetselect && PilotOrder.bControlled)
	{
		if (UJetselectFlightComputerComponent* Computer = GetOwner()->FindComponentByClass<UJetselectFlightComputerComponent>())
		{
			if (PilotOrder.bThrust)
			{
				Computer->SetTargetVelocity(PilotOrder.TrackingVelocity);
			}
			else
			{
				Computer->FreeTranslation();
			}
			bSaturated |= Computer->GetReport().Status == EJetselectStatus::Saturated;
		}
	}
#endif
}

FString UFlightweaveAgentComponent::GetStatusText() const
{
	if (!bHasOrder)
	{
		return TEXT("no order yet");
	}
	return FString::Printf(TEXT("%hs, %hs (%hs)"),
		flightweave::describe(Order.kind), flightweave::describe(Order.status), flightweave::describe(Order.reason));
}
