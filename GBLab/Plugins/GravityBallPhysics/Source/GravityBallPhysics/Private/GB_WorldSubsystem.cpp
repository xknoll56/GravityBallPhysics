// Fill out your copyright notice in the Description page of Project Settings.


#include "GB_WorldSubsystem.h"
#include "GB_ColliderComponent.h"
#include "GB_WorldManager.h"
#include "DrawDebugHelpers.h"
#include "EngineUtils.h"
#include "UObject/ConstructorHelpers.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"

void UGB_WorldSubsystem::Initialize(FSubsystemCollectionBase& collection)
{
    Super::Initialize(collection);
    UE_LOG(LogTemp, Warning, TEXT("Initialized"));
}

void UGB_WorldSubsystem::Deinitialize()
{
    // Clean up references/resources here
    Super::Deinitialize();
    UE_LOG(LogTemp, Warning, TEXT("Deinitialized"));
}

#include "Components/PrimitiveComponent.h"

static void disableUnrealPhysicsOnComponent(UPrimitiveComponent* component)
{
    if (!IsValid(component))
        return;

    component->SetSimulatePhysics(false);
    component->SetGenerateOverlapEvents(false);
    component->SetNotifyRigidBodyCollision(false);
    component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
}

static void disableUnrealPhysicsOnActor(AActor* actor)
{
    if (!IsValid(actor))
        return;

    actor->SetActorEnableCollision(false);

    TArray<UPrimitiveComponent*> primitives;
    actor->GetComponents<UPrimitiveComponent>(primitives);

    for (UPrimitiveComponent* primitive : primitives)
    {
        disableUnrealPhysicsOnComponent(primitive);
    }

    TArray<AActor*> attachedActors;
    actor->GetAttachedActors(attachedActors);

    for (AActor* attachedActor : attachedActors)
    {
        disableUnrealPhysicsOnActor(attachedActor);
    }
}

void UGB_WorldSubsystem::OnWorldBeginPlay(UWorld& inWorld)
{
    Super::OnWorldBeginPlay(inWorld);

    manager = nullptr;

    for (TActorIterator<AGB_WorldManager> It(&inWorld); It; ++It)
    {
        AGB_WorldManager* candidate = *It;
        if (!IsValid(candidate))
            continue;

        UE_LOG(LogTemp, Warning, TEXT("Found manager: %s | Class: %s"),
            *candidate->GetPathName(),
            *candidate->GetClass()->GetName());

        if (!manager)
        {
            manager = candidate;
        }
        else
        {
            UE_LOG(
                LogTemp,
                Error,
                TEXT("Multiple managers! Selected: %s | Additional: %s"),
                *manager->GetPathName(),
                *candidate->GetPathName()
            );
        }
    }

    if (!IsValid(manager) && autoSpawnManager)
    {
        UE_LOG(LogTemp, Warning, TEXT("No manager found; spawning native manager."));
        manager = inWorld.SpawnActor<AGB_WorldManager>();
    }
}
void UGB_WorldSubsystem::registerActorBodies()
{
    for (TActorIterator<AActor> It(GetWorld()); It; ++It)
    {
        AActor* actor = *It;
        if (!IsValid(actor))
            continue;

        UGB_BodyComponent* bodyComponent =
            actor->FindComponentByClass<UGB_BodyComponent>();

        if (!IsValid(bodyComponent))
            continue;

        disableUnrealPhysicsOnActor(actor);

        UE_LOG(
            LogTemp,
            Warning,
            TEXT("Found body actor: %s"),
            *actor->GetName()
        );

        // Initialize the body here
        GBBody* pBody = simulation.createBody(bodyComponent->mass, bodyComponent->isStatic);
        bodyComponent->pBody = pBody;

        FVector actorPosition = actor->GetActorLocation();
        FQuat actorRotation = actor->GetActorQuat();
        pBody->transform = GBTransform(gravityBallToGBVector(actorPosition), gravityBallToGBQuat(actorRotation));
        pBody->dynamicFriction = bodyComponent->dynamicFriction;
        pBody->pData = new FString(
            actor->Tags.IsEmpty() ? FString() : actor->Tags[0].ToString()
        );
        pBody->isKinematic = bodyComponent->isKinematic;
        pBody->isTrigger = bodyComponent->isTrigger;
        pBody->useGravity = bodyComponent->usesGravity;

        const FVector actorScale = actor->GetActorScale3D();

        if (pBody == nullptr)
        {
            UE_LOG(LogTemp, Error, TEXT("pBody is null for %s"), *actor->GetName());
            continue;
        }

        UE_LOG(LogTemp, Warning, TEXT("Adding %s to bodyActorMap"), *actor->GetName());
        bodyActorMap.Add(pBody, actor);
        bodyComponentMap.Add(pBody, bodyComponent);


        TArray<AActor*> children;
        actor->GetAttachedActors(children);

        for (AActor* childActor : children)
        {
            if (!IsValid(childActor))
                continue;

            UGB_ColliderComponent* colliderComponent =
                childActor->FindComponentByClass<UGB_ColliderComponent>();

            if (!IsValid(colliderComponent))
                continue;

            USceneComponent* rootComponent = childActor->GetRootComponent();

            if (!IsValid(rootComponent))
            {
                continue;
            }

            const FTransform bodyTransform = actor->GetActorTransform();
            const FTransform colliderWorldTransform = childActor->GetActorTransform();

            const FTransform localTransform =
                colliderWorldTransform.GetRelativeTransform(bodyTransform);

            const FVector localPosition = localTransform.GetLocation();
            const FQuat localRotation = localTransform.GetRotation();
            const FVector localScale = localTransform.GetScale3D();

            FVector dimensions = FVector::ZeroVector;

            UStaticMeshComponent* meshComponent =
                childActor->FindComponentByClass<UStaticMeshComponent>();


            dimensions = actorScale.GetAbs() * localScale.GetAbs();

            if (meshComponent)
            {
                dimensions = meshComponent->GetComponentScale();
            }

            GBVector3 gbDims = { (float)dimensions.X * 0.5f, (float)dimensions.Y * 0.5f, (float)dimensions.Z * 0.5f };
            GBTransform localTrans;
            localTrans.position = gravityBallToGBVector(localPosition);
            localTrans.rotation = gravityBallToGBQuat(localRotation);

            UE_LOG(LogTemp, Warning, TEXT("dimensions: %s"), *dimensions.ToString());

            GBCollider* pCollider = nullptr;
            switch (colliderComponent->shape)
            {
            case EGBShapeType::Sphere:
                pCollider = static_cast<GBCollider*>(simulation.attachSphereCollider(pBody, gbDims.x, localTrans, true, false));
                break;
            case EGBShapeType::Box:
                pCollider = static_cast<GBCollider*>(simulation.attachBoxCollider(pBody, gbDims, localTrans, true, false));
                break;
            case EGBShapeType::Capsule:
                pCollider = static_cast<GBCollider*>(simulation.attachCapsuleCollider(pBody, gbDims.x,  gbDims.z * 2.0f, localTrans, true, false));
                break;
            }

            pCollider->pData = new FString(
                childActor->Tags.IsEmpty() ? FString() : childActor->Tags[0].ToString()
            );

            colliderComponent->pCollider = pCollider;
            bodyComponent->colliders.Add(pCollider, colliderComponent);
            bodyComponent->actorColliderMap.Add(childActor, colliderComponent);

            //TMap<AActor*, FVector> childPositionMap;
            //for (AActor* otherChild : children)
            //{
            //    if (otherChild != childActor && IsValid(otherChild))
            //    {
            //        childPositionMap.Add(otherChild, otherChild->GetActorLocation());
            //    }
            //}

            //    FVector curActorPos = actor->GetActorLocation();
            //    actor->SetActorLocation(gravityBallToFVector(pBody->transform.position));
            //    FVector delta = actor->GetActorLocation() - curActorPos;

            //    TArray<UActorComponent*> components;
            //    actor->GetComponents<UActorComponent>(components);

            //    for (UActorComponent* component : components)
            //    {
            //        if (UStaticMeshComponent* mesh = Cast<UStaticMeshComponent>(component))
            //        {
            //            USceneComponent* parent = mesh->GetAttachParent();

            //            if (parent)
            //            {
            //                FVector localDelta =
            //                    parent->GetComponentTransform().InverseTransformVector(delta);

            //                mesh->SetRelativeLocation(
            //                    mesh->GetRelativeLocation() - localDelta
            //                );
            //            }
            //        }
            //    }

            //childActor->SetActorLocation(gravityBallToFVector(pCollider->transform.position));
            //for (auto& otherChildPair : childPositionMap)
            //{
            //    otherChildPair.Key->SetActorLocation(otherChildPair.Value);
            //}


        }

		for (auto& colliderCompPair : bodyComponent->colliders)
		{
            UGB_ColliderComponent* colliderComp = colliderCompPair.Value;
            colliderComp->localPosition = colliderComp->GetOwner()->GetRootComponent()->GetRelativeLocation();
            AActor* colliderActor = colliderComp->GetOwner();
			if (colliderComp->shape == EGBShapeType::Capsule)
			{
				UStaticMesh* sphereMesh = LoadObject<UStaticMesh>(
					nullptr,
					TEXT("/Engine/BasicShapes/Sphere.Sphere")
				);

                if (!IsValid(sphereMesh))
                {
                    UE_LOG(
                        LogTemp,
                        Error,
                        TEXT("Capsule visual mesh missing for %s; skipping visuals."),
                        *actor->GetPathName()
                    );

                    continue;
                }

				UStaticMeshComponent* topSphere =
					NewObject<UStaticMeshComponent>(colliderActor, NAME_None, RF_Transactional);

                disableUnrealPhysicsOnComponent(topSphere);
				topSphere->RegisterComponent();
				topSphere->AttachToComponent(
                    colliderActor->GetRootComponent(),
					FAttachmentTransformRules::KeepWorldTransform
				);

				UStaticMeshComponent* bottomSphere =
					NewObject<UStaticMeshComponent>(colliderActor, NAME_None, RF_Transactional);

                disableUnrealPhysicsOnComponent(bottomSphere);
				bottomSphere->RegisterComponent();
				bottomSphere->AttachToComponent(
                    colliderActor->GetRootComponent(),
					FAttachmentTransformRules::KeepWorldTransform
				);

				topSphere->SetStaticMesh(sphereMesh);
				bottomSphere->SetStaticMesh(sphereMesh);

				GBCapsuleCollider* pCap = static_cast<GBCapsuleCollider*>(colliderComp->pCollider);
				GBVector3 lower, upper;
				pCap->extractSphereLocations(upper, lower);


				topSphere->SetWorldLocation(gravityBallToFVector(upper));
				bottomSphere->SetWorldLocation(gravityBallToFVector(lower));
                topSphere->SetWorldScale3D(FVector(pCap->radius, pCap->radius, pCap->radius)*2.0f);
                bottomSphere->SetWorldScale3D(FVector(pCap->radius, pCap->radius, pCap->radius)*2.0f);

                AActor* cylinderActor = colliderComp->GetOwner();

                UStaticMeshComponent* cylinderMesh =
                    cylinderActor->FindComponentByClass<UStaticMeshComponent>();

                UMaterialInterface* material = cylinderMesh->GetMaterial(0);

                topSphere->SetMaterial(0, material);
                bottomSphere->SetMaterial(0, material);

			}
		}
        TArray<UPrimitiveComponent*> primitives;
        actor->GetComponents<UPrimitiveComponent>(primitives);

        for (UPrimitiveComponent* primitive : primitives)
        {
            primitive->SetGenerateOverlapEvents(false);
            primitive->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        }
	}

    for (auto bodyComponentPair : bodyComponentMap)
    {
        GBBody* pBody = bodyComponentPair.Key;
        UGB_BodyComponent* bodyComponent = bodyComponentPair.Value;
        simulation.recenterMass(pBody);

        // Synchronize parent actor with recentered physics body
        AActor* bodyActor = bodyComponent->GetOwner();

        bodyActor->SetActorLocationAndRotation(
            gravityBallToFVector(pBody->transform.position),
            gravityBallToFQuat(pBody->transform.rotation)
        );

        FName folderName = FName(
            *FString::Printf(TEXT("Body_%d"), pBody->id)
        );

        bodyActor->SetFolderPath(folderName);

        // Now synchronize child collider actors
        for (auto colliderComponentPair : bodyComponent->colliders)
        {
            GBCollider* pCol = colliderComponentPair.Key;
            UGB_ColliderComponent* colliderComp = colliderComponentPair.Value;
            AActor* colliderActor = colliderComp->GetOwner();

            colliderActor->SetActorRelativeLocation(
                gravityBallToFVector(pCol->localTransform.position)
            );

            colliderActor->DetachFromActor(FDetachmentTransformRules::KeepWorldTransform);
            colliderActor->SetFolderPath(folderName);
        }
    }
    //simulation.init();

}

void UGB_WorldSubsystem::updateSimulationActors()
{
    for (auto& bodyIt : simulation.rigidBodies)
    {
        GBBody* pBody = bodyIt.get();

        if (!pBody || pBody->isStatic)
            continue;

        AActor** pBodyActor = bodyActorMap.Find(pBody);

        if (pBodyActor && IsValid(*pBodyActor))
        {
            (*pBodyActor)->SetActorLocationAndRotation(
                gravityBallToFVector(pBody->transform.position),
                gravityBallToFQuat(pBody->transform.rotation),
                false
            );
        }

		UGB_BodyComponent** pBodyComponent = bodyComponentMap.Find(pBody);
		if (pBodyComponent && IsValid(*pBodyComponent))
		{
			for (auto colliderComponentPair : (*pBodyComponent)->colliders)
			{
				GBCollider* pCol = colliderComponentPair.Key;
				UGB_ColliderComponent* colliderComp = colliderComponentPair.Value;

				colliderComp->GetOwner()->SetActorLocation(
					gravityBallToFVector(pCol->transform.position)
				);
				colliderComp->GetOwner()->SetActorRotation(
					gravityBallToFQuat(pCol->transform.rotation)
				);
			}
		}
	}
}
void UGB_WorldSubsystem::updateSimulation(float dt)
{
    simulation.step(dt);
}

void UGB_WorldSubsystem::gravityBallDebugDrawLine(FVector point1, FVector point2, float thickness, FColor color, bool gbDimensions)
{
    DrawDebugLine(GetWorld(), point1 * 100.0f, point2 * 100.0f, color, false);
}

void UGB_WorldSubsystem::gravityBallDebugDrawBox(FVector position, FQuat rotation, FVector halfExtents, FColor color, bool gbDimensions)
{
    if (gbDimensions)
    {
        position *= 100.0f;
        halfExtents *= 100.0f;
    }
    DrawDebugBox(
        GetWorld(),
        position,             // FVector
        halfExtents,        // FVector
        rotation,           // FQuat
        color);
}
void UGB_WorldSubsystem::gravityBallDebugDrawSphere(FVector position, FQuat rotation, float radius, FColor color, bool gbDimensions)
{
    if (gbDimensions)
    {
        position *= 100.0f;
        radius *= 100.0f;
    }
    DrawDebugSphere(
        GetWorld(),
        position,
        radius,
        32,
        color,
        false,
        -1.0f,
        0,
        0.5f
    );
}
void UGB_WorldSubsystem::gravityBallDebugDrawCapsule(FVector position, FQuat rotation, float radius, float halfHeight, FColor color, bool gbDimensions)
{
    if (gbDimensions)
    {
        position *= 100.0f;
        radius *= 100.0f;
        halfHeight *= 100.0f;
    }

    DrawDebugCapsule(GetWorld(),
        position,
        halfHeight + radius,
        radius,
        rotation,
        color);

}
void UGB_WorldSubsystem::gravityBallDebugDrawBox(const GBBoxCollider& box, FColor color)
{
    FVector pos = gravityBallToFVector(box.transform.position);
    FVector halfExtents = gravityBallToFVector(box.halfExtents);
    FQuat rot = gravityBallToFQuat(box.transform.rotation);
    DrawDebugBox(
        GetWorld(),
        pos,             // FVector
        halfExtents,        // FVector
        rot,           // FQuat
        color);
}
void UGB_WorldSubsystem::gravityBallDebugDrawSphere(const GBSphereCollider& sphere, FColor color)
{
    FVector pos = gravityBallToFVector(sphere.transform.position);
    float radius = sphere.radius * 100.0f;
    FQuat rot = gravityBallToFQuat(sphere.transform.rotation);

    DrawDebugCapsule(GetWorld(),
        pos,
        radius,
        radius,
        rot,
        color);
}
void UGB_WorldSubsystem::gravityBallDebugDrawCapsule(const GBCapsuleCollider& capsule, FColor color)
{
    FVector pos = gravityBallToFVector(capsule.transform.position);
    float height = capsule.height * 50.0f;
    float radius = capsule.radius * 100.0f;
    FQuat rot = gravityBallToFQuat(capsule.transform.rotation);

    DrawDebugCapsule(GetWorld(),
        pos,
        height + radius,
        radius,
        rot,
        color);
}

void UGB_WorldSubsystem::debugDrawSimulationActors()
{
    for (auto& bodyIt : simulation.rigidBodies)
    {
        GBBody* pBody = bodyIt.get();

        if (!pBody)
            continue;

        UGB_BodyComponent** pBodyComponent =
            bodyComponentMap.Find(pBody);

        if (!pBodyComponent || !IsValid(*pBodyComponent))
            continue;

        for (auto& colliderCompPair : (*pBodyComponent)->colliders)
        {
            UGB_ColliderComponent* colliderComponent = colliderCompPair.Value;
            if (!IsValid(colliderComponent))
                continue;

            GBCollider* pCol = colliderComponent->pCollider;
            FColor drawColor = colliderComponent->debugDrawColor;

            if (!pCol)
                continue;

            switch (pCol->type)
            {
            case ColliderType::Sphere:
            {
                GBSphereCollider* pSphere =
                    static_cast<GBSphereCollider*>(pCol);

                gravityBallDebugDrawSphere(*pSphere, drawColor);
                break;
            }

            case ColliderType::Box:
            {
                GBBoxCollider* pBox =
                    static_cast<GBBoxCollider*>(pCol);

                gravityBallDebugDrawBox(*pBox, drawColor);
                break;
            }

            case ColliderType::Capsule:
            {
                GBCapsuleCollider* pCap =
                    static_cast<GBCapsuleCollider*>(pCol);

                gravityBallDebugDrawCapsule(*pCap, drawColor);
                break;
            }
            }
        }
    }
}

void UGB_WorldSubsystem::configureActorClasses(
    TSubclassOf<AActor> newBodyActorClass,
    TSubclassOf<AActor> newBoxColliderActorClass,
    TSubclassOf<AActor> newSphereColliderActorClass,
    TSubclassOf<AActor> newCapsuleColliderActorClass)
{
    bodyActorClass = newBodyActorClass;
    boxColliderActorClass = newBoxColliderActorClass;
    sphereColliderActorClass = newSphereColliderActorClass;
    capsuleColliderActorClass = newCapsuleColliderActorClass;
}

AActor* UGB_WorldSubsystem::gravityBallAddBody(
    FVector position,
    FRotator rotation,
    float mass,
    bool isStatic,
    bool isKinematic,
    bool usesGravity,
    float dynamicFriction, 
    bool gbDimensions)
{
    UWorld* world = GetWorld();

    if (!IsValid(world) || !bodyActorClass)
    {
        return nullptr;
    }

    if (gbDimensions)
    {
        position *= 100.0f;
    }

    AActor* bodyActor = world->SpawnActor<AActor>(
        bodyActorClass,
        position,
        rotation
    );

    if (!IsValid(bodyActor))
    {
        return nullptr;
    }

    UGB_BodyComponent* bodyComponent =
        bodyActor->FindComponentByClass<UGB_BodyComponent>();

    if (!IsValid(bodyComponent))
    {
        bodyActor->Destroy();
        return nullptr;
    }

    bodyComponent->isStatic = isStatic;
    bodyComponent->mass = mass;
    bodyComponent->dynamicFriction = dynamicFriction;
    bodyComponent->usesGravity = usesGravity;
    bodyComponent->isKinematic = isKinematic;

    return bodyActor;
}

AActor* UGB_WorldSubsystem::gravityBallAttachBoxCollider(AActor* bodyActor, FVector localPos, FRotator localRotation, FVector halfExtents, bool gbDimensions)
{
    UWorld* world = GetWorld();

    if (!IsValid(world) || !IsValid(bodyActor) || !boxColliderActorClass)
    {
        return nullptr;
    }

    AActor* boxActor = world->SpawnActor<AActor>(
        boxColliderActorClass,
        FVector::ZeroVector,
        FRotator::ZeroRotator
    );

    if (!IsValid(boxActor))
    {
        return nullptr;
    }

    boxActor->AttachToActor(
        bodyActor,
        FAttachmentTransformRules::KeepRelativeTransform
    );

    if (gbDimensions)
    {
        localPos *= 100.0f;
    }

    boxActor->SetActorRelativeLocation(localPos);
    boxActor->SetActorRelativeRotation(localRotation);
    boxActor->SetActorScale3D(halfExtents);

    return boxActor;
}

AActor* UGB_WorldSubsystem::gravityBallAttachSphereCollider(AActor* bodyActor, FVector localPos, FRotator localRotation, float radius, bool gbDimensions)
{
    UWorld* world = GetWorld();

    if (!IsValid(world) || !IsValid(bodyActor) || !boxColliderActorClass)
    {
        return nullptr;
    }

    AActor* sphereActor = world->SpawnActor<AActor>(
        sphereColliderActorClass,
        FVector::ZeroVector,
        FRotator::ZeroRotator
    );

    if (!IsValid(sphereActor))
    {
        return nullptr;
    }

    sphereActor->AttachToActor(
        bodyActor,
        FAttachmentTransformRules::KeepRelativeTransform
    );

    if (gbDimensions)
    {
        localPos *= 100.0f;
    }

    sphereActor->SetActorRelativeLocation(localPos);
    sphereActor->SetActorRelativeRotation(localRotation);
    sphereActor->SetActorScale3D(FVector(radius, radius, radius));

    return sphereActor;
}

AActor* UGB_WorldSubsystem::gravityBallAttachCapsuleCollider(AActor* bodyActor, FVector localPos, FRotator localRotation, float radius, float halfHeight, bool gbDimensions)
{
    UWorld* world = GetWorld();

    if (!IsValid(world) || !IsValid(bodyActor) || !boxColliderActorClass)
    {
        return nullptr;
    }

    AActor* capsuleActor = world->SpawnActor<AActor>(
        capsuleColliderActorClass,
        FVector::ZeroVector,
        FRotator::ZeroRotator
    );

    if (!IsValid(capsuleActor))
    {
        return nullptr;
    }

    capsuleActor->AttachToActor(
        bodyActor,
        FAttachmentTransformRules::KeepRelativeTransform
    );

    if (gbDimensions)
    {
        localPos *= 100.0f;
    }

    capsuleActor->SetActorRelativeLocation(localPos);
    capsuleActor->SetActorRelativeRotation(localRotation);
    capsuleActor->SetActorScale3D(FVector(radius*2.0, radius*2.0, halfHeight));

    return capsuleActor;
}

//bool UGB_WorldSubsystem::DoesSupportWorldType(
//    EWorldType::Type worldType) const
//{
//    return worldType == EWorldType::Game ||
//        worldType == EWorldType::PIE;
//}