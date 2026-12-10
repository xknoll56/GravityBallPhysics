// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "GB_ColliderComponent.h"
#include "GBSimulation.h"
#include "GB_BodyComponent.generated.h"


UCLASS( ClassGroup=(Custom), meta=(BlueprintSpawnableComponent) )
class GRAVITYBALLPHYSICS_API  UGB_BodyComponent : public UActorComponent
{
	GENERATED_BODY()

public:	
	// Sets default values for this component's properties
	UGB_BodyComponent();

protected:
	// Called when the game starts
	virtual void BeginPlay() override;


public:	

	GBBody* pBody = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	bool isStatic = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	bool isKinematic = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	bool isTrigger = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	bool usesGravity = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	float mass = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	float dynamicFriction = 0.3f;

	TMap<GBCollider*, UGB_ColliderComponent*> colliders;

	TMap<AActor*, UGB_ColliderComponent*> actorColliderMap;
};
