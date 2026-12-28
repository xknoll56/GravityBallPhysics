// Fill out your copyright notice in the Description page of Project Settings.


#include "GB_WorldManager.h"
#include "GB_WorldSubsystem.h"

// Sets default values
AGB_WorldManager::AGB_WorldManager()
{
	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;
	configureActorClasses();
}

void AGB_WorldManager::PostInitializeComponents()
{
	Super::PostInitializeComponents();

	worldSubsystem = GetWorld()->GetSubsystem<UGB_WorldSubsystem>();

	if (!IsValid(worldSubsystem))
		return;

	worldSubsystem->configureActorClasses(bodyActorClass, boxColliderActor,
		sphereColliderActor, capsuleColliderActor);

	UE_LOG(LogTemp, Warning, TEXT("post initialize components"));

}

// Called when the game starts or when spawned
void AGB_WorldManager::BeginPlay()
{
	Super::BeginPlay();

	worldSubsystem->registerActorBodies();

	UE_LOG(LogTemp, Warning, TEXT("world manager initialized"));

	lateInit();

}

// Called every frame
void AGB_WorldManager::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	worldSubsystem->updateSimulation(DeltaTime);

	if (updateSimulationActors)
		worldSubsystem->updateSimulationActors();

	if (debugDrawActors)
		worldSubsystem->debugDrawSimulationActors();
}

void AGB_WorldManager::gravityBallAddEnterListener(
	UGB_BodyComponent* pBodyComponent,
	FGBEnterCallback callback)
{
	if (pBodyComponent)
	{
		worldSubsystem->simulation.addEnterListener(
			pBodyComponent->pBody,
			[this, callback](const GBManifold& manifold, GBBody* pOther)
			{
				if (!IsValid(worldSubsystem))
					return;

				AActor** foundActor = worldSubsystem->bodyActorMap.Find(pOther);
				FGBManifold blueprintManifold = FGBManifold::fromGBManifold(manifold, pOther);
				UGB_BodyComponent** thisFoundBody = worldSubsystem->bodyComponentMap.Find(blueprintManifold.thisBody);
				if (thisFoundBody)
				{
					blueprintManifold.thisBodyComponent = *thisFoundBody;
					for (int i = 0; i < manifold.numContacts; i++)
					{
						GBContact contact = manifold.contacts[i];
						if (contact.pIncident->pBody == (*thisFoundBody)->pBody)
						{
							if (blueprintManifold.thisBodyComponent->colliders.Find(contact.pIncident))
							{
								blueprintManifold.thisBodyCollidersComponents.Add(blueprintManifold.thisBodyComponent->colliders[contact.pIncident]);
							}
						}
						else if (contact.pReference->pBody == (*thisFoundBody)->pBody)
						{
							if (blueprintManifold.thisBodyComponent->colliders.Find(contact.pReference))
							{
								blueprintManifold.thisBodyCollidersComponents.Add(blueprintManifold.thisBodyComponent->colliders[contact.pReference]);
							}
						}
					}
				}
				if (foundActor && IsValid(*foundActor))
				{
					callback.ExecuteIfBound(*foundActor, blueprintManifold);
				}
			}
		);
		UE_LOG(LogTemp, Warning, TEXT("Function callback setup"));
	}
}


void AGB_WorldManager::gravityBallAddStayListener(
	UGB_BodyComponent* pBodyComponent,
	FGBEnterCallback callback)
{
	if (pBodyComponent)
	{
		worldSubsystem->simulation.addStayListener(
			pBodyComponent->pBody,
			[this, callback](const GBManifold& manifold, GBBody* pOther)
			{
				if (!IsValid(worldSubsystem))
					return;

				AActor** foundActor = worldSubsystem->bodyActorMap.Find(pOther);
				FGBManifold blueprintManifold = FGBManifold::fromGBManifold(manifold, pOther);
				UGB_BodyComponent** thisFoundBody = worldSubsystem->bodyComponentMap.Find(blueprintManifold.thisBody);
				if (thisFoundBody)
				{
					blueprintManifold.thisBodyComponent = *thisFoundBody;
					for (int i = 0; i < manifold.numContacts; i++)
					{
						GBContact contact = manifold.contacts[i];
						if (contact.pIncident->pBody == (*thisFoundBody)->pBody)
						{
							if (blueprintManifold.thisBodyComponent->colliders.Find(contact.pIncident))
							{
								blueprintManifold.thisBodyCollidersComponents.Add(blueprintManifold.thisBodyComponent->colliders[contact.pIncident]);
							}
						}
						else if (contact.pReference->pBody == (*thisFoundBody)->pBody)
						{
							if (blueprintManifold.thisBodyComponent->colliders.Find(contact.pReference))
							{
								blueprintManifold.thisBodyCollidersComponents.Add(blueprintManifold.thisBodyComponent->colliders[contact.pReference]);
							}
						}
					}
				}
				if (foundActor && IsValid(*foundActor))
				{
					callback.ExecuteIfBound(*foundActor, blueprintManifold);
				}
			}
		);
		UE_LOG(LogTemp, Warning, TEXT("Function callback setup"));
	}
}

void AGB_WorldManager::gravityBallAddExitListener(
	UGB_BodyComponent* pBodyComponent,
	FGBEnterCallback callback)
{
	if (pBodyComponent)
	{
		worldSubsystem->simulation.addExitListener(
			pBodyComponent->pBody,
			[this, callback](const GBManifold& manifold, GBBody* pOther)
			{
				if (!IsValid(worldSubsystem))
					return;

				AActor** foundActor = worldSubsystem->bodyActorMap.Find(pOther);
				FGBManifold blueprintManifold = FGBManifold::fromGBManifold(manifold, pOther);
				UGB_BodyComponent** thisFoundBody = worldSubsystem->bodyComponentMap.Find(blueprintManifold.thisBody);
				if (thisFoundBody)
				{
					blueprintManifold.thisBodyComponent = *thisFoundBody;
					for (int i = 0; i < manifold.numContacts; i++)
					{
						GBContact contact = manifold.contacts[i];
						if (contact.pIncident->pBody == (*thisFoundBody)->pBody)
						{
							if (blueprintManifold.thisBodyComponent->colliders.Find(contact.pIncident))
							{
								blueprintManifold.thisBodyCollidersComponents.Add(blueprintManifold.thisBodyComponent->colliders[contact.pIncident]);
							}
						}
						else if (contact.pReference->pBody == (*thisFoundBody)->pBody)
						{
							if (blueprintManifold.thisBodyComponent->colliders.Find(contact.pReference))
							{
								blueprintManifold.thisBodyCollidersComponents.Add(blueprintManifold.thisBodyComponent->colliders[contact.pReference]);
							}
						}
					}
				}
				if (foundActor && IsValid(*foundActor))
				{
					callback.ExecuteIfBound(*foundActor, blueprintManifold);
				}
			}
		);
		UE_LOG(LogTemp, Warning, TEXT("Function callback setup"));
	}
}

void AGB_WorldManager::gravityBallSetBodyTransform(UGB_BodyComponent* pBodyComponent, FTransform transform)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		const FVector position = transform.GetLocation();
		const FQuat rotation = transform.GetRotation();

		GBVector3 newPosition(
			(float)position.X,
			(float)position.Y,
			(float)position.Z
		);

		GBQuaternion newRot(
			(float)rotation.W,
			(float)rotation.X,
			(float)rotation.Y,
			(float)rotation.Z
		);

		pBodyComponent->pBody->transform = GBTransform(newPosition, newRot);
	}
}

TArray<AActor*> AGB_WorldManager::gravityBallGetColliderActors(UGB_BodyComponent* pBodyComponent)
{
	TArray<AActor*> colliderActors;
	if (pBodyComponent)
	{
		for (auto colliderIt : pBodyComponent->colliders)
		{
			colliderActors.Add(colliderIt.Value->GetOwner());
		}
	}
	return colliderActors;
}
void AGB_WorldManager::gravityBallSetBodyVelocity(UGB_BodyComponent* pBodyComponent, FGBVector3 velocity)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		if(pBody->isSleeping)
			pBody->wake();
		pBody->velocity = velocity.toGBVector();
		pBody->forceAccum = GBVector3(0, 0, 0);
	}
}

void AGB_WorldManager::gravityBallResetBody(UGB_BodyComponent* pBodyComponent)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		pBody->reset();
	}
}

void AGB_WorldManager::gravityBallSetBodyAngularVelocity(UGB_BodyComponent* pBodyComponent, FVector angularVelocity)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		GBVector3 newAngularVelocity(
			(float)angularVelocity.X,
			(float)angularVelocity.Y,
			(float)angularVelocity.Z
		);
		if (pBody->isSleeping)
			pBody->wake();
		pBody->angularVelocity = newAngularVelocity;
		pBody->torqueAccum = GBVector3(0, 0, 0);
	}
}

UGB_BodyComponent* AGB_WorldManager::gravityBallGetValidActorBodyComponent(AActor* pBodyActor)
{
	if (!IsValid(pBodyActor) || !IsValid(worldSubsystem))
		return nullptr;
	GBBody* const* pGBBody = worldSubsystem->bodyActorMap.FindKey(pBodyActor);
	if (pGBBody)
	{
		UGB_BodyComponent** pBodyComponent = worldSubsystem->bodyComponentMap.Find(*pGBBody);

		if (pBodyComponent)
		{
			UGB_BodyComponent* bodyComponent = *pBodyComponent;

			if (IsValid(bodyComponent) && bodyComponent->pBody)
			{
				return bodyComponent;
			}
		}
	}

	return nullptr;
}

void AGB_WorldManager::gravityBallSetBodyPosition(UGB_BodyComponent* pBodyComponent, FVector position)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		pBody->transform.position = GBVector3((float)position.X, (float)position.Y, (float)position.Z);

		pBodyComponent->GetOwner()->SetActorLocation(worldSubsystem->gravityBallToFVector(pBody->transform.position), false);
	}
}

void AGB_WorldManager::gravityBallWake(UGB_BodyComponent* pBodyComponent)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		pBody->wake();
	}
}

void AGB_WorldManager::gravityBallSleep(UGB_BodyComponent* pBodyComponent)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		pBody->reset();
		pBody->isSleeping = true;
	}
}


void AGB_WorldManager::gravityBallSetBodyRotation(UGB_BodyComponent* pBodyComponent, FQuat rotation)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		pBody->transform.rotation = GBQuaternion(rotation.W, rotation.X, rotation.Y, rotation.Z);
	}
}
FVector AGB_WorldManager::gravityBallGetBodyPosition(UGB_BodyComponent* pBodyComponent)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		return FVector(pBody->transform.position.x,
			pBody->transform.position.y,
			pBody->transform.position.z);
	}

	return FVector();
}

void AGB_WorldManager::gravityBallWaitToSleep(UGB_BodyComponent* pBodyComponent)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		if (!pBody->isSleeping)
		{
			pBody->reset();
		}
	}
}

int AGB_WorldManager::gravityBallBodyIsSleeping(UGB_BodyComponent* pBodyComponent)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		if (pBody->isSleeping)
			return 1;
	}
	return 0;
}

void AGB_WorldManager::gravityBallBodySetSleeping(UGB_BodyComponent* pBodyComponent)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		pBody->isSleeping = true;
	}

}

void AGB_WorldManager::gravityBallBodySetIsKinematic(UGB_BodyComponent* pBodyComponent, int value, bool usesGravity)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		pBody->isKinematic = (bool)value;
		pBody->useGravity = usesGravity;

		//  Kinematic bodies seem to drift
		pBodyComponent->GetOwner()->SetActorLocation(worldSubsystem->gravityBallToFVector(pBody->transform.position), false);
		for (auto& colCompPair : pBodyComponent->colliders)
		{
			UGB_ColliderComponent* pColComp = colCompPair.Value;
			pColComp->GetOwner()->SetActorRelativeLocation(pColComp->localPosition);
		}
	}
}

FQuat AGB_WorldManager::gravityBallGetBodyRotation(UGB_BodyComponent* pBodyComponent)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		return FQuat(pBody->transform.rotation.x,
			pBody->transform.rotation.y,
			pBody->transform.rotation.z,
			pBody->transform.rotation.w);
	}

	return FQuat();
}

int AGB_WorldManager::gravityBallGetHasStaticAttachment(
	UGB_BodyComponent* pBodyComponent)
{
	if (!pBodyComponent || !pBodyComponent->pBody)
		return 0;

	return pBodyComponent->pBody->hasStaticAttachment() ? 1 : 0;
}

void AGB_WorldManager::gravityBallAddImpulseForce(UGB_BodyComponent* pBodyComponent, FGBVector3 impulse)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		pBody->addForce(impulse.toGBVector());
	}
}

void AGB_WorldManager::gravityBallAddImpulseTorque(UGB_BodyComponent* pBodyComponent, FGBVector3 torque)
{
	if (pBodyComponent)
	{
		GBBody* pBody = pBodyComponent->pBody;
		pBody->addTorque(torque.toGBVector());
	}
}

FGBVector3 AGB_WorldManager::gravityBallMakeVector3(float x, float y, float z)
{
	return FGBVector3(x, y, z);
}
FGBQuaternion AGB_WorldManager::gravityBallMakeQuaternion(float w, float x, float y, float z)
{
	return FGBQuaternion(w, x, y, z);
}
FGBQuaternion AGB_WorldManager::gravityBallMakeQuaternionFromAngleAxis(FGBVector3 axis, float angle)
{
	GBQuaternion q = GBQuaternion::fromAxisAngle(axis.toGBVector().normalized(), angle);
	return FGBQuaternion::fromGBQuaternion(q);
}
FGBQuaternion AGB_WorldManager::gravityBallMakeQuaternionFromEulerAngles(FGBVector3 eulerAngles)
{
	GBQuaternion q = GBQuaternion::fromEuler(eulerAngles.y, eulerAngles.z, eulerAngles.x);
	return FGBQuaternion::fromGBQuaternion(q);
}
FGBQuaternion AGB_WorldManager::gravityBallMakeQuaternionLookAt(FGBVector3 eye, FGBVector3 target, FGBVector3 up)
{
	GBQuaternion q = GBQuaternion::lookAt(eye.toGBVector(), target.toGBVector(), up.toGBVector());
	return FGBQuaternion::fromGBQuaternion(q);
}

void AGB_WorldManager::configureActorClasses()
{
	static ConstructorHelpers::FClassFinder<AActor> bodyBP(
		TEXT("/GravityBallPhysics/Blueprints/GB_Body"));

	static ConstructorHelpers::FClassFinder<AActor> boxBP(
		TEXT("/GravityBallPhysics/Blueprints/GB_BoxCollider"));

	static ConstructorHelpers::FClassFinder<AActor> sphereBP(
		TEXT("/GravityBallPhysics/Blueprints/GB_SphereCollider"));

	static ConstructorHelpers::FClassFinder<AActor> capsuleBP(
		TEXT("/GravityBallPhysics/Blueprints/GB_CapsuleCollider"));

	if (bodyBP.Succeeded())
		bodyActorClass = bodyBP.Class;

	if (boxBP.Succeeded())
		boxColliderActor = boxBP.Class;

	if (sphereBP.Succeeded())
		sphereColliderActor = sphereBP.Class;

	if (capsuleBP.Succeeded())
		capsuleColliderActor = capsuleBP.Class;
}

TArray<UGB_BodyComponent*> AGB_WorldManager::gravityBallGetBodiesFromTag(FString tag)
{
	TArray<UGB_BodyComponent*> bodies;

	if (!IsValid(worldSubsystem))
		return bodies;

	for (auto& bodyIt : worldSubsystem->simulation.rigidBodies)
	{
		GBBody* pBody = bodyIt.get();

		if (!pBody || !pBody->pData)
			continue;

		const FString* tagPtr =
			static_cast<const FString*>(pBody->pData);

		if (tagPtr->Compare(tag, ESearchCase::IgnoreCase) != 0)
			continue;

		if (UGB_BodyComponent** bodyCompPtr = worldSubsystem->bodyComponentMap.Find(pBody))
		{
			if (IsValid(*bodyCompPtr))
				bodies.Add(*bodyCompPtr);
		}
	}

	return bodies;
}

TArray<UGB_ColliderComponent*> AGB_WorldManager::gravityBallGetBodyCollidersFromTag(UGB_BodyComponent* pBodyComponent, FString tag)
{
	TArray<UGB_ColliderComponent*> colliders;

	if (!IsValid(worldSubsystem))
		return colliders;

	if (pBodyComponent)
	{
		for (auto& colliderCompPair : pBodyComponent->colliders)
		{
			UGB_ColliderComponent* colliderComp = colliderCompPair.Value;
			if (colliderComp->pCollider && colliderComp->pCollider->pData)
			{
				const FString* tagPtr =
					static_cast<const FString*>(colliderComp->pCollider->pData);

				if (tagPtr->Compare(tag, ESearchCase::IgnoreCase) != 0)
					continue;

				colliders.Add(colliderComp);
			}
		}
	}

	return colliders;
}

void AGB_WorldManager::gravityBallAttachCapsuleAsBallJoint(UGB_BodyComponent* pBodyRoot, UGB_BodyComponent* pAttachmentChildBody, AActor* pAttchmentChildColliderActor)
{
	UGB_ColliderComponent** ppColComp = pAttachmentChildBody->actorColliderMap.Find(pAttchmentChildColliderActor);
	if (ppColComp && IsValid(*ppColComp) && pBodyRoot->pBody)
	{
		GBCapsuleCollider* pCap = static_cast<GBCapsuleCollider*>((*ppColComp)->pCollider);
		worldSubsystem->simulation.attachCapsuleBallJoint(pBodyRoot->pBody, pCap);
	}

}

FGBAABB AGB_WorldManager::gravityBallMakeAABB(FGBVector3 center, FGBVector3 halfExtents)
{
	FGBAABB aabb(center, halfExtents);
	return aabb;
}

//TArray<FGBAABB> AGB_WorldManager::sampleGrids(FGBAABB sampleRegion)
//{
//	std::vector<int> sampledGridsIndices;
//	TArray<FGBAABB> retArr;
//	if (IsValid(worldSubsystem))
//	{
//		sampledGridsIndices = worldSubsystem->simulation.gridMap.sampleGridIndices(sampleRegion.toGBAABB());
//		for (int i : sampledGridsIndices)
//		{
//			GBAABB aabb = worldSubsystem->simulation.gridMap.grids[i].aabb;
//			retArr.Add(FGBAABB::fromGBAABB(aabb));
//		}
//	}
//
//	return retArr;
//}