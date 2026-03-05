// MazeGrid.h
// Manages the 2D grid representation of the maze

#pragma once

#include "CoreMinimal.h"
#include "GridNode.h"
#include "MazeGrid.generated.h"

/**
 * UMazeGrid - Manages the 2D grid of nodes for pathfinding
 * Handles grid creation, world scanning, and neighbor queries
 */
UCLASS(BlueprintType)
class MAZEPATHFINDER_API UMazeGrid : public UObject
{
    GENERATED_BODY()

public:
    UMazeGrid();

    /**
     * Initialize the grid with given dimensions and cell size
     * @param InGridWidth - Number of cells in X direction
     * @param InGridHeight - Number of cells in Y direction
     * @param InCellSize - Size of each cell in world units
     * @param InGridOrigin - World position of the grid's bottom-left corner
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    void InitializeGrid(int32 InGridWidth, int32 InGridHeight, float InCellSize, FVector InGridOrigin);

    /**
     * Scan the world for obstacles and mark cells as walkable/blocked
     * Uses line traces to detect walls
     * @param World - The world context
     * @param WallTag - Tag used to identify wall actors (optional)
     * @param TraceHeight - Height from which to trace down
     * @param WallHeightThreshold - Minimum height difference to consider as wall
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    void ScanWorldForObstacles(UWorld* World, FName WallTag = NAME_None, float TraceHeight = 500.0f, float WallHeightThreshold = 50.0f);

    /**
     * Get a node at specific grid coordinates
     * @param X - Grid X coordinate
     * @param Y - Grid Y coordinate
     * @return Pointer to the node, or nullptr if out of bounds
     */
    FGridNode* GetNode(int32 X, int32 Y);
    const FGridNode* GetNode(int32 X, int32 Y) const;

    /**
     * Get a node by its linear index
     * @param Index - Linear index in the nodes array
     * @return Pointer to the node, or nullptr if out of bounds
     */
    FGridNode* GetNodeByIndex(int32 Index);
    const FGridNode* GetNodeByIndex(int32 Index) const;

    /**
     * Convert world position to grid coordinates
     * @param WorldPosition - Position in world space
     * @param OutX - Output grid X coordinate
     * @param OutY - Output grid Y coordinate
     * @return True if position is within grid bounds
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    bool WorldToGrid(FVector WorldPosition, int32& OutX, int32& OutY) const;

    /**
     * Convert grid coordinates to world position (center of cell)
     * @param X - Grid X coordinate
     * @param Y - Grid Y coordinate
     * @return World position at center of the cell
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    FVector GridToWorld(int32 X, int32 Y) const;

    /**
     * Get all walkable neighbors of a node
     * @param X - Grid X coordinate of the node
     * @param Y - Grid Y coordinate of the node
     * @param bIncludeDiagonals - Whether to include diagonal neighbors
     * @return Array of neighbor node indices
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    TArray<int32> GetNeighborIndices(int32 X, int32 Y, bool bIncludeDiagonals = false) const;

    /**
     * Get the linear index for grid coordinates
     * @param X - Grid X coordinate
     * @param Y - Grid Y coordinate
     * @return Linear index, or -1 if out of bounds
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    int32 GetNodeIndex(int32 X, int32 Y) const;

    /**
     * Check if grid coordinates are valid
     * @param X - Grid X coordinate
     * @param Y - Grid Y coordinate
     * @return True if coordinates are within grid bounds
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    bool IsValidCoordinate(int32 X, int32 Y) const;

    /**
     * Reset all pathfinding data in the grid (keeps walkability)
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    void ResetPathfindingData();

    /**
     * Calculate Manhattan distance heuristic between two nodes
     * @param FromX - Start X coordinate
     * @param FromY - Start Y coordinate
     * @param ToX - End X coordinate
     * @param ToY - End Y coordinate
     * @return Manhattan distance multiplied by cell size
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    float GetManhattanDistance(int32 FromX, int32 FromY, int32 ToX, int32 ToY) const;

    /**
     * Calculate Euclidean distance heuristic between two nodes
     * @param FromX - Start X coordinate
     * @param FromY - Start Y coordinate
     * @param ToX - End X coordinate
     * @param ToY - End Y coordinate
     * @return Euclidean distance
     */
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    float GetEuclideanDistance(int32 FromX, int32 FromY, int32 ToX, int32 ToY) const;

    // Getters
    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    int32 GetGridWidth() const { return GridWidth; }

    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    int32 GetGridHeight() const { return GridHeight; }

    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    float GetCellSize() const { return CellSize; }

    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    FVector GetGridOrigin() const { return GridOrigin; }

    UFUNCTION(BlueprintCallable, Category = "Maze Grid")
    int32 GetTotalNodes() const { return Nodes.Num(); }

    // Direct access to nodes array (for algorithms)
    TArray<FGridNode>& GetNodes() { return Nodes; }
    const TArray<FGridNode>& GetNodes() const { return Nodes; }

protected:
    // Grid dimensions
    UPROPERTY(BlueprintReadOnly, Category = "Maze Grid")
    int32 GridWidth;

    UPROPERTY(BlueprintReadOnly, Category = "Maze Grid")
    int32 GridHeight;

    // Size of each cell in world units
    UPROPERTY(BlueprintReadOnly, Category = "Maze Grid")
    float CellSize;

    // World position of grid origin (bottom-left corner)
    UPROPERTY(BlueprintReadOnly, Category = "Maze Grid")
    FVector GridOrigin;

    // Array of all nodes in the grid
    UPROPERTY()
    TArray<FGridNode> Nodes;

private:
    /**
     * Check if a cell is blocked by performing a trace
     * @param World - World context
     * @param CellCenter - Center position of the cell
     * @param WallTag - Tag to identify walls
     * @param TraceHeight - Height to trace from
     * @param WallHeightThreshold - Height threshold for walls
     * @return True if cell is blocked
     */
    bool IsCellBlocked(UWorld* World, FVector CellCenter, FName WallTag, float TraceHeight, float WallHeightThreshold) const;
};
