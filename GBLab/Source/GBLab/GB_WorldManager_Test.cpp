// Fill out your copyright notice in the Description page of Project Settings.


#include "GB_WorldManager_Test.h"
#include "GB_WorldSubsystem.h"

AGB_WorldManager_Test::AGB_WorldManager_Test()
{

}
void AGB_WorldManager_Test::BeginPlay()
{
	Super::BeginPlay();

    if (!pin1BodyActor || !pin2BodyActor)
        return;

    UGB_BodyComponent* pbc =
        gravityBallGetValidActorBodyComponent(pin1BodyActor);

    UGB_BodyComponent* pbc1 =
        gravityBallGetValidActorBodyComponent(pin2BodyActor);

    if (!pbc || !pbc1)
        return;

    // First pin
    GBTransform body1Transform;
    body1Transform.position = { 0.65f, 0, 10 };
    body1Transform.rotation = GBQuaternion::fromAxisAngle({ 1,0,0 }, GB_PI * 0.5f);

    // Second pin
    GBTransform body2Transform;
    body2Transform.position = { 0, 0, 10.65 };

    pbc->pBody->transform = body1Transform;
    pbc1->pBody->transform = body2Transform;
    pbc->pBody->velocity = { 2,0,0 }; 

    // Shared hinge pivot
    GBVector3 worldAnchor(0, 0, 10.0f);

    // Hinge rotates around X
    GBVector3 worldAxis(1, 0, 0);

    UGB_WorldSubsystem* subsystem = worldSubsystem.Get();
    if (subsystem)
    {
        subsystem->simulation.createHingeJoint(
            pbc->pBody,
            pbc1->pBody,
            worldAnchor,
            worldAnchor,
            worldAxis
        );
    }
}

void AGB_WorldManager_Test::PostInitializeComponents()
{
	Super::PostInitializeComponents();

	UGB_WorldSubsystem* subsystem = worldSubsystem.Get();
	if (subsystem)
	{
		pin1BodyActor = subsystem->gravityBallAddBody();
		pin2BodyActor = subsystem->gravityBallAddBody();
		AActor* capsule1Actor = subsystem->gravityBallAttachCapsuleCollider(pin1BodyActor, FVector(), UE::Math::TRotator<double>::ZeroRotator,
			0.15f, 0.5f);
		AActor* capsule2Actor = subsystem->gravityBallAttachCapsuleCollider(pin2BodyActor, FVector(), UE::Math::TRotator<double>::ZeroRotator,
			0.15f, 0.5f);
	}
}

void AGB_WorldManager_Test::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
}