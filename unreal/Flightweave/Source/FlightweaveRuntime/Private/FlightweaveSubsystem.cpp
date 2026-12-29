// NEVER COMPILED AGAINST UNREAL. See unreal/README.md.
#include "FlightweaveSubsystem.h"

#include "Components/PrimitiveComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "FlightweaveAgentComponent.h"
#include "GameFramework/Actor.h"
#include "Misc/CoreDelegates.h"

DEFINE_LOG_CATEGORY(LogFlightweave);

namespace fwu = flightweave_unreal;

namespace
{
	// The pose of an actor's root body, for a contact or a group's leader.
	template <class TBody>
	void ReadPose(TBody& Out, const fwu::WorldFrame& Frame, const AActor& Actor)
	{
		const UPrimitiveComponent* Root = Cast<UPrimitiveComponent>(Actor.GetRootComponent());
		const FVector Location = Actor.GetActorLocation();
		const bool bPhysics = Root && Root->IsSimulatingPhysics();
		fwu::set_pose(Out, Frame, Location,
			bPhysics ? Root->GetPhysicsLinearVelocityAtPoint(Location) : Actor.GetVelocity(),
			Actor.GetActorQuat(),
			bPhysics ? Root->GetPhysicsAngularVelocityInRadians() : FVector::ZeroVector);
	}
}

void UFlightweaveSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Previous = MakeUnique<flightweave::Memory>();
	Next = MakeUnique<flightweave::Memory>();
	OriginShiftHandle = FCoreDelegates::PostWorldOriginOffset.AddUObject(this, &UFlightweaveSubsystem::OnWorldOriginShifted);
}

void UFlightweaveSubsystem::Deinitialize()
{
	FCoreDelegates::PostWorldOriginOffset.Remove(OriginShiftHandle);
	Super::Deinitialize();
}

TStatId UFlightweaveSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UFlightweaveSubsystem, STATGROUP_Tickables);
}

void UFlightweaveSubsystem::Register(UFlightweaveAgentComponent* Agent)
{
	Agents.AddUnique(Agent);
}

void UFlightweaveSubsystem::Unregister(UFlightweaveAgentComponent* Agent)
{
	Agents.Remove(Agent);
}

void UFlightweaveSubsystem::SetGroupTarget(int64 GroupId, const FFlightweaveGroupTarget& Target)
{
	if (GroupId < 0)
	{
		return;
	}
	FGroup& Group = Groups.FindOrAdd(GroupId);
	// A new destination or leader starts a new leg. A leader that merely moves does not.
	if (Group.Target.Leader != Target.Leader || !Group.Target.Location.Equals(Target.Location))
	{
		++Group.Revision;
	}
	Group.Target = Target;
}

void UFlightweaveSubsystem::RemoveGroup(int64 GroupId)
{
	Groups.Remove(GroupId);
}

void UFlightweaveSubsystem::AddContact(AActor* Actor, double Radius, bool bMoves)
{
	if (Actor && Radius > 0)
	{
		RemoveContact(Actor);
		Contacts.Add({Actor, Radius, bMoves});
	}
}

void UFlightweaveSubsystem::RemoveContact(AActor* Actor)
{
	Contacts.RemoveAll([Actor](const FContact& Contact) { return Contact.Actor == Actor; });
}

// Between two steps, and both halves together: the frame the inputs are converted with, and
// the positions flightweave remembers.
void UFlightweaveSubsystem::RebaseFrame(FVector NewOrigin, FVector NewVelocity)
{
	const flightweave::FrameShift Shift = fwu::rebased(Frame, fwu::metres(NewOrigin), fwu::metres(NewVelocity));
	flightweave::rebase(*Previous, Shift);
	// Orders in flight were issued in the old frame. They are replaced at the next tick;
	// until then the agents would convert them with the new frame, so do the rebase right
	// before a coordination tick, or accept one period of a shifted reference.
}

// Unreal moved every world coordinate by OldOrigin - NewOrigin. The frame origin moves with
// them and nothing changes inside flightweave.
void UFlightweaveSubsystem::OnWorldOriginShifted(UWorld* World, FIntVector OldOrigin, FIntVector NewOrigin)
{
	if (World == GetWorld())
	{
		fwu::world_origin_shifted(Frame, FVector(OldOrigin - NewOrigin));
	}
}

void UFlightweaveSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	// ORDER WITHIN A FRAME (read from LevelTick.cpp, not observed): tickable objects such as
	// this subsystem are ticked after the frame's physics and its actor tick groups. So this
	// runs on the world as physics left it, with DeltaTime the step physics just took, which
	// is why the frame is advanced here before the snapshot is read: frame and bodies are
	// then at the same instant. The agent components tick in TG_PrePhysics of the NEXT frame
	// and find the frame and their order as this function left them. If the engine ticked
	// this before physics instead, a moving frame would be one step ahead of the bodies.
	//
	// A fixed coordination clock under a variable frame rate. A long frame skips ticks, which
	// flightweave allows (the time that passed is the tick difference times the period); it
	// never runs two steps on the same world state.
	Time += DeltaTime;
	Frame = fwu::advance(Frame, DeltaTime);
	const flightweave::Tick TickIndex = static_cast<flightweave::Tick>(FMath::FloorToDouble(Time / Period)) + 1;
	if (!bStepped || TickIndex > LastTick)
	{
		Coordinate(TickIndex);
	}
	if (bDrawDebug)
	{
		DrawDebug();
	}
}

// Capacity is bound outside the step and only grows.
void UFlightweaveSubsystem::Reserve()
{
	flightweave::Limits Needed = Limits;
	Needed.agents = FMath::Max<uint32>(Needed.agents, static_cast<uint32>(SnapshotAgents.Num()));
	Needed.groups = FMath::Max<uint32>(Needed.groups, static_cast<uint32>(SnapshotGroups.Num()));
	Needed.contacts = FMath::Max<uint32>(Needed.contacts, static_cast<uint32>(SnapshotContacts.Num()));
	if (Workspace.bound() && Needed == Limits)
	{
		return;
	}
	Limits = Needed;
	WorkspaceStorage.SetNumUninitialized(static_cast<int32>(flightweave::workspace_bytes(Limits)));
	Workspace = flightweave::Workspace();
	Workspace.bind({WorkspaceStorage.GetData(), static_cast<size_t>(WorkspaceStorage.Num())}, Limits);
}

void UFlightweaveSubsystem::Coordinate(flightweave::Tick TickIndex)
{
	// 1. Everything, in one snapshot: all agents of all groups, all group targets, all contacts.
	SnapshotAgents.Reset();
	SnapshotComponents.Reset();
	for (const TWeakObjectPtr<UFlightweaveAgentComponent>& Weak : Agents)
	{
		UFlightweaveAgentComponent* Agent = Weak.Get();
		flightweave::Agent Entry;
		if (Agent && Agent->FillAgent(Entry))
		{
			SnapshotAgents.Add(Entry);
			SnapshotComponents.Add(Agent);
		}
	}

	SnapshotGroups.Reset();
	for (const TPair<int64, FGroup>& Pair : Groups)
	{
		flightweave::Group Entry;
		Entry.id = static_cast<flightweave::Id>(Pair.Key);
		Entry.mode = Pair.Value.Target.bFormation ? flightweave::GroupMode::Formation : flightweave::GroupMode::School;
		Entry.revision = Pair.Value.Revision;
		if (const AActor* Leader = Pair.Value.Target.Leader.Get())
		{
			ReadPose(Entry.frame, Frame, *Leader);
		}
		else if (Pair.Value.Target.Leader.IsExplicitlyNull())
		{
			Entry.frame.position = fwu::position(Frame, Pair.Value.Target.Location);
			Entry.frame.velocity = fwu::velocity(Frame, FVector::ZeroVector);
		}
		else
		{
			// The leader is gone. Say so; never let a missing track become the origin.
			Entry.frame.valid = false;
		}
		SnapshotGroups.Add(Entry);
	}

	SnapshotContacts.Reset();
	for (const FContact& Contact : Contacts)
	{
		if (const AActor* Actor = Contact.Actor.Get())
		{
			flightweave::Contact Entry;
			// Contacts have their own id space; the actor's unique id is stable while it lives.
			Entry.id = static_cast<flightweave::Id>(Actor->GetUniqueID());
			Entry.kind = Contact.bMoves ? flightweave::ContactKind::Traffic : flightweave::ContactKind::Obstacle;
			ReadPose(Entry, Frame, *Actor);
			Entry.proxy.radius = fwu::metres(Contact.Radius);
			SnapshotContacts.Add(Entry);
		}
	}

	Reserve();
	Orders.SetNum(SnapshotAgents.Num(), EAllowShrinking::No);

	flightweave::Snapshot World;
	World.clock.tick = TickIndex;
	World.clock.dt = Period;
	World.clock.seed = Seed;
	World.clock.frame_revision = Frame.revision;
	World.agents = {SnapshotAgents.GetData(), static_cast<size_t>(SnapshotAgents.Num())};
	World.groups = {SnapshotGroups.GetData(), static_cast<size_t>(SnapshotGroups.Num())};
	World.contacts = {SnapshotContacts.GetData(), static_cast<size_t>(SnapshotContacts.Num())};

	// 2. One step for all of it.
	LastResult = flightweave::step(World, Config, *Previous, *Next, Workspace,
		{Orders.GetData(), static_cast<size_t>(Orders.Num())});
	bStepped = true;
	LastTick = TickIndex;

	if (!LastResult.committed)
	{
		// Nothing was written and Previous is intact. The agents keep flying their last
		// orders, which brake by themselves when they expire.
		UE_LOG(LogFlightweave, Warning, TEXT("flightweave tick %llu rejected: %hs, %hs"),
			static_cast<unsigned long long>(TickIndex), flightweave::describe(LastResult.status), flightweave::describe(LastResult.problem));
		return;
	}
	Swap(Previous, Next);

	// 3. Orders back to their pilots. step() writes them in ascending agent id, which is not
	// the order of the snapshot, so match by id. (Quadratic, which is fine for a sketch; a
	// game with hundreds of agents sorts SnapshotComponents by id once and walks both.)
	for (int32 Index = 0; Index < static_cast<int32>(LastResult.guidance_count); ++Index)
	{
		const flightweave::Guidance& Order = Orders[Index];
		for (UFlightweaveAgentComponent* Agent : SnapshotComponents)
		{
			if (static_cast<flightweave::Id>(Agent->AgentId) == Order.id)
			{
				Agent->ReceiveOrder(Order, Period);
				break;
			}
		}
	}
}

// Proxy spheres coloured by status, and a line to whatever limits each agent. Drawing reads
// the last orders only; it never feeds back into coordination.
void UFlightweaveSubsystem::DrawDebug() const
{
#if ENABLE_DRAW_DEBUG
	const UWorld* World = GetWorld();
	for (const TWeakObjectPtr<UFlightweaveAgentComponent>& Weak : Agents)
	{
		const UFlightweaveAgentComponent* Agent = Weak.Get();
		const AActor* Owner = Agent ? Agent->GetOwner() : nullptr;
		if (!Owner || !Agent->HasOrder())
		{
			continue;
		}
		const flightweave::Guidance& Order = Agent->GetOrder();
		const FColor Color =
			Order.status == flightweave::Status::Valid ? FColor::Green :
			Order.status <= flightweave::Status::LimitedAuthority ? FColor::Yellow : FColor::Red;
		const FVector Location = Owner->GetActorLocation();
		DrawDebugSphere(World, Location, static_cast<float>(Agent->Radius), 12, Color);
		DrawDebugLine(World, Location, Location + Agent->GetPilotOrder().Velocity, Color);
		if (Order.limiting_kind == flightweave::Entity::Agent)
		{
			for (const TWeakObjectPtr<UFlightweaveAgentComponent>& Other : Agents)
			{
				if (Other.IsValid() && Other->GetOwner() && static_cast<flightweave::Id>(Other->AgentId) == Order.limiting_id)
				{
					DrawDebugLine(World, Location, Other->GetOwner()->GetActorLocation(), FColor::Orange);
				}
			}
		}
	}
#endif
}
