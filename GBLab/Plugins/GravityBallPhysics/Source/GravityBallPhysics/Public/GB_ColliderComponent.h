// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "GBSimulation.h"
#include "GB_ColliderComponent.generated.h"

UENUM(BlueprintType)
enum class EGBShapeType : uint8
{
	Sphere  UMETA(DisplayName = "Sphere"),
	Box     UMETA(DisplayName = "Box"),
	Capsule UMETA(DisplayName = "Capsule")
};

UCLASS( ClassGroup=(Custom), meta=(BlueprintSpawnableComponent) )
class GRAVITYBALLPHYSICS_API  UGB_ColliderComponent : public UActorComponent
{
	GENERATED_BODY()

public:	
	// Sets default values for this component's properties
	UGB_ColliderComponent();

protected:
	// Called when the game starts
	virtual void BeginPlay() override;

public:	

	GBCollider* pCollider = nullptr;


	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	EGBShapeType shape = EGBShapeType::Sphere;
	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	FColor debugDrawColor = FColor::Red;

	FVector localPosition;
};
