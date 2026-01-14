"""
Data Models and Schemas
Pydantic models for API requests/responses and internal data structures
"""

from pydantic import BaseModel, Field, validator
from typing import List, Dict, Optional, Any, Literal
from datetime import datetime
from enum import Enum


# ============================================================================
# Enums
# ============================================================================

class NodeType(str, Enum):
    """Node types in the knowledge graph"""
    DECISION = "DECISION"
    VALUE = "VALUE"
    INSIGHT = "INSIGHT"
    AGGREGATED = "AGGREGATED"
    KPI = "KPI"


class RelationType(str, Enum):
    """Relationship types in the knowledge graph"""
    RELATES = "RELATES"
    OWNS_VALUE_STREAM = "OWNS_VALUE_STREAM"
    ANALYZES = "ANALYZES"
    CALCULATED_FROM = "CALCULATED_FROM"
    EVALUATED_BY = "EVALUATED_BY"
    AGGREGATES = "AGGREGATES"
    INCORPORATES = "INCORPORATES"
    CAUSES = "CAUSES"
    DEGRADES = "DEGRADES"
    TRIGGERS = "TRIGGERS"
    CORRELATES = "CORRELATES"
    INVERSELY_CORRELATES = "INVERSELY_CORRELATES"
    POSITIVELY_CORRELATES = "POSITIVELY_CORRELATES"
    DETERMINES_RATE = "DETERMINES_RATE"
    CONTRIBUTES_TO = "CONTRIBUTES_TO"


class ProcessingStatus(str, Enum):
    """Document processing status"""
    PENDING = "pending"
    PROCESSING = "processing"
    COMPLETED = "completed"
    FAILED = "failed"


# ============================================================================
# Graph Models
# ============================================================================

class GraphNode(BaseModel):
    """Knowledge graph node"""
    id: str = Field(..., description="Unique node identifier")
    key: str = Field(..., description="Human-readable label")
    type: NodeType = Field(..., description="Node type")
    level: int = Field(..., ge=1, le=5, description="Hierarchical level (1-5)")
    description: Optional[str] = Field(None, description="Node description")
    value: Optional[Any] = Field(None, description="Node value/metric")
    properties: Dict[str, Any] = Field(default_factory=dict, description="Additional properties")
    
    class Config:
        json_schema_extra = {
            "example": {
                "id": "VP_RAN_PLANNING",
                "key": "VP RAN Planning",
                "type": "DECISION",
                "level": 1,
                "description": "Executive decision node",
                "value": 92.5,
                "properties": {"threshold": 90}
            }
        }


class GraphEdge(BaseModel):
    """Knowledge graph edge"""
    source: str = Field(..., description="Source node ID")
    target: str = Field(..., description="Target node ID")
    relation: str = Field(..., description="Relationship type")
    score: float = Field(1.0, ge=0, le=1, description="Confidence score")
    weight: float = Field(1.0, ge=0, le=1, description="Relationship strength")
    description: Optional[str] = Field(None, description="Edge description")
    properties: Dict[str, Any] = Field(default_factory=dict, description="Additional properties")
    
    class Config:
        json_schema_extra = {
            "example": {
                "source": "VP_RAN_PLANNING",
                "target": "CONGESTION_RELIEF_PROGRAM",
                "relation": "OWNS_VALUE_STREAM",
                "score": 0.95,
                "weight": 0.85,
                "description": "VP owns this value stream"
            }
        }


class KnowledgeGraph(BaseModel):
    """Complete knowledge graph"""
    nodes: List[GraphNode] = Field(default_factory=list, description="Graph nodes")
    edges: List[GraphEdge] = Field(default_factory=list, description="Graph edges")
    metadata: Dict[str, Any] = Field(default_factory=dict, description="Graph metadata")
    
    @validator('edges')
    def validate_edges(cls, edges, values):
        """Validate that all edges reference existing nodes"""
        if 'nodes' not in values:
            return edges
        
        node_ids = {node.id for node in values['nodes']}
        for edge in edges:
            if edge.source not in node_ids:
                raise ValueError(f"Edge source '{edge.source}' not found in nodes")
            if edge.target not in node_ids:
                raise ValueError(f"Edge target '{edge.target}' not found in nodes")
        
        return edges
    
    class Config:
        json_schema_extra = {
            "example": {
                "nodes": [
                    {"id": "node1", "key": "Node 1", "type": "DECISION", "level": 1}
                ],
                "edges": [
                    {"source": "node1", "target": "node2", "relation": "RELATES"}
                ],
                "metadata": {"source": "document.pdf", "created_at": "2024-01-01"}
            }
        }


# ============================================================================
# Document Models
# ============================================================================

class DocumentChunk(BaseModel):
    """Text chunk from document"""
    chunk_id: str = Field(..., description="Unique chunk identifier")
    document_id: str = Field(..., description="Parent document ID")
    content: str = Field(..., description="Chunk text content")
    chunk_index: int = Field(..., ge=0, description="Chunk position in document")
    metadata: Dict[str, Any] = Field(default_factory=dict, description="Chunk metadata")
    embedding: Optional[List[float]] = Field(None, description="Vector embedding")


class DocumentMetadata(BaseModel):
    """Document metadata"""
    filename: str = Field(..., description="Original filename")
    file_type: str = Field(..., description="File extension")
    file_size: int = Field(..., ge=0, description="File size in bytes")
    upload_timestamp: datetime = Field(default_factory=datetime.utcnow)
    processing_status: ProcessingStatus = Field(default=ProcessingStatus.PENDING)
    num_chunks: Optional[int] = Field(None, ge=0, description="Number of text chunks")
    error_message: Optional[str] = Field(None, description="Error message if processing failed")


class Document(BaseModel):
    """Complete document representation"""
    document_id: str = Field(..., description="Unique document identifier")
    content: str = Field(..., description="Full document content")
    metadata: DocumentMetadata = Field(..., description="Document metadata")
    chunks: List[DocumentChunk] = Field(default_factory=list, description="Document chunks")


# ============================================================================
# API Request Models
# ============================================================================

class DocumentUploadResponse(BaseModel):
    """Response after document upload"""
    document_id: str = Field(..., description="Assigned document ID")
    filename: str = Field(..., description="Uploaded filename")
    file_size: int = Field(..., description="File size in bytes")
    status: ProcessingStatus = Field(..., description="Processing status")
    message: str = Field(..., description="Status message")
    
    class Config:
        json_schema_extra = {
            "example": {
                "document_id": "doc_123abc",
                "filename": "report.pdf",
                "file_size": 1024000,
                "status": "processing",
                "message": "Document uploaded successfully and queued for processing"
            }
        }


class GraphGenerationRequest(BaseModel):
    """Request to generate knowledge graph"""
    document_ids: List[str] = Field(..., min_items=1, description="Document IDs to process")
    query: Optional[str] = Field(None, description="Optional query to guide extraction")
    node_types: Optional[List[NodeType]] = Field(None, description="Node types to extract")
    max_nodes: Optional[int] = Field(100, ge=1, le=1000, description="Maximum nodes to extract")
    
    class Config:
        json_schema_extra = {
            "example": {
                "document_ids": ["doc_123abc", "doc_456def"],
                "query": "Extract congestion management hierarchy",
                "max_nodes": 50
            }
        }


class GraphGenerationResponse(BaseModel):
    """Response after graph generation"""
    task_id: str = Field(..., description="Task tracking ID")
    status: str = Field(..., description="Task status")
    graph: Optional[KnowledgeGraph] = Field(None, description="Generated graph")
    processing_time: Optional[float] = Field(None, description="Processing time in seconds")
    message: str = Field(..., description="Status message")
    
    class Config:
        json_schema_extra = {
            "example": {
                "task_id": "task_789xyz",
                "status": "completed",
                "graph": {"nodes": [], "edges": []},
                "processing_time": 12.5,
                "message": "Knowledge graph generated successfully"
            }
        }


class QueryRequest(BaseModel):
    """Request to query documents"""
    query: str = Field(..., min_length=1, description="Search query")
    document_ids: Optional[List[str]] = Field(None, description="Specific documents to search")
    top_k: int = Field(5, ge=1, le=20, description="Number of results to return")
    similarity_threshold: float = Field(0.7, ge=0, le=1, description="Minimum similarity score")
    
    class Config:
        json_schema_extra = {
            "example": {
                "query": "What are the main congestion indicators?",
                "top_k": 5,
                "similarity_threshold": 0.7
            }
        }


class QueryResult(BaseModel):
    """Single query result"""
    chunk_id: str = Field(..., description="Chunk identifier")
    document_id: str = Field(..., description="Source document ID")
    content: str = Field(..., description="Relevant text content")
    similarity_score: float = Field(..., ge=0, le=1, description="Similarity score")
    metadata: Dict[str, Any] = Field(default_factory=dict, description="Additional metadata")


class QueryResponse(BaseModel):
    """Response to query request"""
    query: str = Field(..., description="Original query")
    results: List[QueryResult] = Field(default_factory=list, description="Query results")
    total_results: int = Field(..., ge=0, description="Total number of results found")
    processing_time: float = Field(..., description="Query processing time")
    
    class Config:
        json_schema_extra = {
            "example": {
                "query": "congestion indicators",
                "results": [],
                "total_results": 5,
                "processing_time": 0.25
            }
        }


# ============================================================================
# Neo4j Export Models
# ============================================================================

class Neo4jExportRequest(BaseModel):
    """Request to export graph to Neo4j"""
    graph: KnowledgeGraph = Field(..., description="Graph to export")
    clear_existing: bool = Field(False, description="Clear existing data before import")
    create_constraints: bool = Field(True, description="Create uniqueness constraints")


class Neo4jExportResponse(BaseModel):
    """Response after Neo4j export"""
    success: bool = Field(..., description="Export success status")
    nodes_created: int = Field(..., ge=0, description="Number of nodes created")
    edges_created: int = Field(..., ge=0, description="Number of edges created")
    processing_time: float = Field(..., description="Export time in seconds")
    message: str = Field(..., description="Status message")
    cypher_script: Optional[str] = Field(None, description="Generated Cypher script")


# ============================================================================
# Agent Models
# ============================================================================

class AgentTask(BaseModel):
    """Task for the agent to execute"""
    task_id: str = Field(..., description="Unique task identifier")
    task_type: Literal["generate_graph", "query_docs", "export_neo4j"] = Field(
        ..., description="Type of task"
    )
    input_data: Dict[str, Any] = Field(..., description="Task input parameters")
    status: str = Field(default="pending", description="Task status")
    created_at: datetime = Field(default_factory=datetime.utcnow)


class AgentResponse(BaseModel):
    """Agent execution response"""
    task_id: str = Field(..., description="Task identifier")
    status: Literal["success", "failed", "partial"] = Field(..., description="Execution status")
    output: Dict[str, Any] = Field(..., description="Task output")
    steps_taken: List[Dict[str, Any]] = Field(default_factory=list, description="Agent steps")
    error: Optional[str] = Field(None, description="Error message if failed")
    execution_time: float = Field(..., description="Total execution time")


# ============================================================================
# Health Check Models
# ============================================================================

class HealthCheck(BaseModel):
    """API health check response"""
    status: Literal["healthy", "degraded", "unhealthy"] = Field(..., description="Health status")
    version: str = Field(..., description="API version")
    timestamp: datetime = Field(default_factory=datetime.utcnow)
    services: Dict[str, bool] = Field(default_factory=dict, description="Service statuses")
    message: Optional[str] = Field(None, description="Additional information")


# ============================================================================
# Error Models
# ============================================================================

class ErrorResponse(BaseModel):
    """Standard error response"""
    error: str = Field(..., description="Error type")
    message: str = Field(..., description="Error message")
    details: Optional[Dict[str, Any]] = Field(None, description="Additional error details")
    timestamp: datetime = Field(default_factory=datetime.utcnow)
    
    class Config:
        json_schema_extra = {
            "example": {
                "error": "ValidationError",
                "message": "Invalid input parameters",
                "details": {"field": "document_id", "issue": "required"},
                "timestamp": "2024-01-01T00:00:00"
            }
        }
