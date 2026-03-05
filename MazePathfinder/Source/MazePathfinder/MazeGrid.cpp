// MazeGrid.cpp
// Implementation of the maze grid system

#include "MazeGrid.h"
#include "Engine/World.h"
#include "DrawDebugHelpers.h"
#include "CollisionQueryParams.h"

UMazeGrid::UMazeGrid()
    : GridWidth(0)
    , GridHeight(0)
    , CellSize(100.0f)
    , GridOrigin(FVector::ZeroVector)
{
}

void UMazeGrid::InitializeGrid(int32 InGridWidth, int32 InGridHeight, float InCellSize, FVector InGridOrigin)
{
    GridWidth = InGridWidth;
    GridHeight = InGridHeight;
    CellSize = InCellSize;
    GridOrigin = InGridOrigin;

    // Clear existing nodes
    Nodes.Empty();
    Nodes.Reserve(GridWidth * GridHeight);

    // Create all nodes
    for (int32 Y = 0; Y < GridHeight; ++Y)
    {
        for (int32 X = 0; X < GridWidth; ++X)
        {
            FVector WorldPos = GridToWorld(X, Y);
            Nodes.Add(FGridNode(X, Y, WorldPos, true)); // Initially all walkable
        }
    }

    UE_LOG(LogTemp, Log, TEXT("MazeGrid initialized: %dx%d cells, CellSize: %.1f, Origin: %s"), 
           GridWidth, GridHeight, CellSize, *GridOrigin.ToString());
}

void UMazeGrid::ScanWorldForObstacles(UWorld* World, FName WallTag, float TraceHeight, float WallHeightThreshold)
{
    if (!World)
    {
        UE_LOG(LogTemp, Error, TEXT("MazeGrid::ScanWorldForObstacles - Invalid World pointer"));
        return;
    }

    int32 BlockedCount = 0;

    for (FGridNode& Node : Nodes)
    {
        bool bIsBlocked = IsCellBlocked(World, Node.WorldPosition, WallTag, TraceHeight, WallHeightThreshold);
        Node.bIsWalkable = !bIsBlocked;
        Node.State = bIsBlocked ? ENodeState::Wall : ENodeState::Unvisited;

        if (bIsBlocked)
        {
            ++BlockedCount;
        }
    }

    UE_LOG(LogTemp, Log, TEXT("MazeGrid scan complete: %d/%d cells blocked"), BlockedCount, Nodes.Num());
}

bool UMazeGrid::IsCellBlocked(UWorld* World, FVector CellCenter, FName WallTag, float TraceHeight, float WallHeightThreshold) const
{
    // Trace from above the cell down to detect obstacles
    FVector TraceStart = CellCenter + FVector(0, 0, TraceHeight);
    FVector TraceEnd = CellCenter - FVector(0, 0, 10.0f); // Slightly below ground level

    FHitResult HitResult;
    FCollisionQueryParams QueryParams;
    QueryParams.bTraceComplex = false;
    QueryParams.bReturnPhysicalMaterial = false;

    // Perform line trace
    bool bHit = World->LineTraceSingleByChannel(
        HitResult,
        TraceStart,
        TraceEnd,
        ECC_Visibility,
        QueryParams
    );

    if (bHit)
    {
        // Check if we hit something with the wall tag (if specified)
        if (!WallTag.IsNone())
        {
            AActor* HitActor = HitResult.GetActor();
            if (HitActor && HitActor->ActorHasTag(WallTag))
            {
                return true; // It's a wall
            }
        }

        // Check height difference - if the hit point is significantly above the cell center, it's a wall
        float HeightDifference = HitResult.ImpactPoint.Z - CellCenter.Z;
        if (HeightDifference > WallHeightThreshold)
        {
            return true; // It's a wall based on height
        }
    }

    return false; // Cell is walkable
}

FGridNode* UMazeGrid::GetNode(int32 X, int32 Y)
{
    int32 Index = GetNodeIndex(X, Y);
    if (Index >= 0 && Index < Nodes.Num())
    {
        return &Nodes[Index];
    }
    return nullptr;
}

const FGridNode* UMazeGrid::GetNode(int32 X, int32 Y) const
{
    int32 Index = GetNodeIndex(X, Y);
    if (Index >= 0 && Index < Nodes.Num())
    {
        return &Nodes[Index];
    }
    return nullptr;
}

FGridNode* UMazeGrid::GetNodeByIndex(int32 Index)
{
    if (Index >= 0 && Index < Nodes.Num())
    {
        return &Nodes[Index];
    }
    return nullptr;
}

const FGridNode* UMazeGrid::GetNodeByIndex(int32 Index) const
{
    if (Index >= 0 && Index < Nodes.Num())
    {
        return &Nodes[Index];
    }
    return nullptr;
}

bool UMazeGrid::WorldToGrid(FVector WorldPosition, int32& OutX, int32& OutY) const
{
    // Calculate relative position from grid origin
    FVector RelativePos = WorldPosition - GridOrigin;

    // Convert to grid coordinates
    OutX = FMath::FloorToInt(RelativePos.X / CellSize);
    OutY = FMath::FloorToInt(RelativePos.Y / CellSize);

    // Check bounds
    return IsValidCoordinate(OutX, OutY);
}

FVector UMazeGrid::GridToWorld(int32 X, int32 Y) const
{
    // Calculate world position at center of cell
    float WorldX = GridOrigin.X + (X * CellSize) + (CellSize * 0.5f);
    float WorldY = GridOrigin.Y + (Y * CellSize) + (CellSize * 0.5f);
    float WorldZ = GridOrigin.Z;

    return FVector(WorldX, WorldY, WorldZ);
}

TArray<int32> UMazeGrid::GetNeighborIndices(int32 X, int32 Y, bool bIncludeDiagonals) const
{
    TArray<int32> Neighbors;
    Neighbors.Reserve(bIncludeDiagonals ? 8 : 4);

    // Cardinal directions (4-connectivity)
    const int32 CardinalDX[] = { 0, 1, 0, -1 };
    const int32 CardinalDY[] = { 1, 0, -1, 0 };

    // Diagonal directions
    const int32 DiagonalDX[] = { 1, 1, -1, -1 };
    const int32 DiagonalDY[] = { 1, -1, 1, -1 };

    // Add cardinal neighbors
    for (int32 i = 0; i < 4; ++i)
    {
        int32 NX = X + CardinalDX[i];
        int32 NY = Y + CardinalDY[i];

        if (IsValidCoordinate(NX, NY))
        {
            const FGridNode* Neighbor = GetNode(NX, NY);
            if (Neighbor && Neighbor->bIsWalkable)
            {
                Neighbors.Add(GetNodeIndex(NX, NY));
            }
        }
    }

    // Add diagonal neighbors if requested
    if (bIncludeDiagonals)
    {
        for (int32 i = 0; i < 4; ++i)
        {
            int32 NX = X + DiagonalDX[i];
            int32 NY = Y + DiagonalDY[i];

            if (IsValidCoordinate(NX, NY))
            {
                const FGridNode* Neighbor = GetNode(NX, NY);
                if (Neighbor && Neighbor->bIsWalkable)
                {
                    // For diagonal movement, also check that the adjacent cardinal cells are walkable
                    // This prevents cutting corners through walls
                    const FGridNode* Adjacent1 = GetNode(X + DiagonalDX[i], Y);
                    const FGridNode* Adjacent2 = GetNode(X, Y + DiagonalDY[i]);

                    if (Adjacent1 && Adjacent1->bIsWalkable && Adjacent2 && Adjacent2->bIsWalkable)
                    {
                        Neighbors.Add(GetNodeIndex(NX, NY));
                    }
                }
            }
        }
    }

    return Neighbors;
}

int32 UMazeGrid::GetNodeIndex(int32 X, int32 Y) const
{
    if (!IsValidCoordinate(X, Y))
    {
        return -1;
    }
    return Y * GridWidth + X;
}

bool UMazeGrid::IsValidCoordinate(int32 X, int32 Y) const
{
    return X >= 0 && X < GridWidth && Y >= 0 && Y < GridHeight;
}

void UMazeGrid::ResetPathfindingData()
{
    for (FGridNode& Node : Nodes)
    {
        Node.ResetPathfindingData();
    }
}

float UMazeGrid::GetManhattanDistance(int32 FromX, int32 FromY, int32 ToX, int32 ToY) const
{
    return FMath::Abs(ToX - FromX) + FMath::Abs(ToY - FromY) * CellSize;
}

float UMazeGrid::GetEuclideanDistance(int32 FromX, int32 FromY, int32 ToX, int32 ToY) const
{
    float DX = static_cast<float>(ToX - FromX);
    float DY = static_cast<float>(ToY - FromY);
    return FMath::Sqrt(DX * DX + DY * DY) * CellSize;
}
