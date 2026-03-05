// GridNode.h
// Represents a single cell/node in the pathfinding grid

#pragma once

#include "CoreMinimal.h"
#include "GridNode.generated.h"

/**
 * Enum representing the state of a node during pathfinding visualization
 */
UENUM(BlueprintType)
enum class ENodeState : uint8
{
    Unvisited   UMETA(DisplayName = "Unvisited"),   // Node has not been processed
    InOpenSet   UMETA(DisplayName = "In Open Set"), // Node is a candidate for exploration
    InClosedSet UMETA(DisplayName = "In Closed Set"), // Node has been fully processed
    Path        UMETA(DisplayName = "Path"),        // Node is part of the final path
    Wall        UMETA(DisplayName = "Wall"),        // Node is blocked/impassable
    Start       UMETA(DisplayName = "Start"),       // Starting node
    End         UMETA(DisplayName = "End")          // Target/end node
};

/**
 * FGridNode - Represents a single cell in the 2D grid
 * Used for pathfinding algorithms (Dijkstra and A*)
 */
USTRUCT(BlueprintType)
struct FGridNode
{
    GENERATED_BODY()

    // Grid coordinates
    UPROPERTY(BlueprintReadOnly, Category = "Grid")
    int32 X;

    UPROPERTY(BlueprintReadOnly, Category = "Grid")
    int32 Y;

    // World position (center of the cell)
    UPROPERTY(BlueprintReadOnly, Category = "Grid")
    FVector WorldPosition;

    // Is this cell walkable (not a wall)?
    UPROPERTY(BlueprintReadOnly, Category = "Grid")
    bool bIsWalkable;

    // Current state for visualization
    UPROPERTY(BlueprintReadOnly, Category = "Grid")
    ENodeState State;

    // Cost from start node (G cost in A*)
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    float GCost;

    // Heuristic cost to end node (H cost in A*)
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    float HCost;

    // Total cost (F = G + H)
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    float FCost;

    // Parent node index for path reconstruction (-1 if no parent)
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    int32 ParentIndex;

    // Default constructor
    FGridNode()
        : X(0)
        , Y(0)
        , WorldPosition(FVector::ZeroVector)
        , bIsWalkable(true)
        , State(ENodeState::Unvisited)
        , GCost(FLT_MAX)
        , HCost(0.0f)
        , FCost(FLT_MAX)
        , ParentIndex(-1)
    {
    }

    // Constructor with coordinates
    FGridNode(int32 InX, int32 InY, FVector InWorldPosition, bool InIsWalkable = true)
        : X(InX)
        , Y(InY)
        , WorldPosition(InWorldPosition)
        , bIsWalkable(InIsWalkable)
        , State(InIsWalkable ? ENodeState::Unvisited : ENodeState::Wall)
        , GCost(FLT_MAX)
        , HCost(0.0f)
        , FCost(FLT_MAX)
        , ParentIndex(-1)
    {
    }

    // Reset pathfinding data (keeps grid position and walkability)
    void ResetPathfindingData()
    {
        if (bIsWalkable)
        {
            State = ENodeState::Unvisited;
        }
        GCost = FLT_MAX;
        HCost = 0.0f;
        FCost = FLT_MAX;
        ParentIndex = -1;
    }

    // Calculate F cost (total cost)
    void CalculateFCost()
    {
        FCost = GCost + HCost;
    }

    // Comparison operator for priority queue (lower F cost = higher priority)
    bool operator<(const FGridNode& Other) const
    {
        // If F costs are equal, prefer lower H cost (closer to goal)
        if (FMath::IsNearlyEqual(FCost, Other.FCost))
        {
            return HCost < Other.HCost;
        }
        return FCost < Other.FCost;
    }

    // Equality operator based on grid coordinates
    bool operator==(const FGridNode& Other) const
    {
        return X == Other.X && Y == Other.Y;
    }

    // Get unique index for this node in a grid of given width
    int32 GetIndex(int32 GridWidth) const
    {
        return Y * GridWidth + X;
    }
};

/**
 * Helper struct for priority queue operations
 * Stores node index and its F cost for efficient sorting
 */
USTRUCT()
struct FNodePriorityEntry
{
    GENERATED_BODY()

    int32 NodeIndex;
    float FCost;
    float HCost; // Used as tiebreaker

    FNodePriorityEntry()
        : NodeIndex(-1)
        , FCost(FLT_MAX)
        , HCost(FLT_MAX)
    {
    }

    FNodePriorityEntry(int32 InIndex, float InFCost, float InHCost = 0.0f)
        : NodeIndex(InIndex)
        , FCost(InFCost)
        , HCost(InHCost)
    {
    }

    // For min-heap: lower F cost should have higher priority
    bool operator<(const FNodePriorityEntry& Other) const
    {
        if (FMath::IsNearlyEqual(FCost, Other.FCost))
        {
            return HCost > Other.HCost; // Reversed for min-heap behavior
        }
        return FCost > Other.FCost; // Reversed for min-heap behavior
    }
};
