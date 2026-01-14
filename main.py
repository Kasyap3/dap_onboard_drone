"""
Main FastAPI Application
REST API for Knowledge Graph Generation System
"""

import os
import uuid
import logging
from pathlib import Path
from typing import List, Optional
from datetime import datetime
import asyncio
from concurrent.futures import ThreadPoolExecutor

from fastapi import FastAPI, File, UploadFile, HTTPException, BackgroundTasks, status
from fastapi.responses import JSONResponse, FileResponse
from fastapi.middleware.cors import CORSMiddleware
import uvicorn

from config import settings, validate_settings, ensure_directories
from models import (
    DocumentUploadResponse, GraphGenerationRequest, GraphGenerationResponse,
    QueryRequest, QueryResponse, Neo4jExportRequest, Neo4jExportResponse,
    HealthCheck, ErrorResponse, KnowledgeGraph, AgentTask,
    ProcessingStatus
)
from document_processor import get_document_processor
from graph_builder import get_graph_builder
from agent import get_agent

# ============================================================================
# Logging Configuration
# ============================================================================

logging.basicConfig(
    level=getattr(logging, settings.LOG_LEVEL),
    format=settings.LOG_FORMAT,
    handlers=[
        logging.FileHandler(settings.LOG_FILE),
        logging.StreamHandler()
    ]
)

logger = logging.getLogger(__name__)

# ============================================================================
# FastAPI Application
# ============================================================================

app = FastAPI(
    title=settings.APP_NAME,
    version=settings.APP_VERSION,
    description="AI-powered Knowledge Graph Generation API with RAG and LLM Agent",
    docs_url="/docs",
    redoc_url="/redoc"
)

# CORS middleware
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],  # Configure appropriately for production
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# ============================================================================
# Global State
# ============================================================================

# Background task executor
executor = ThreadPoolExecutor(max_workers=settings.MAX_WORKERS)

# In-memory storage for demo (use database in production)
uploaded_documents = {}
processing_tasks = {}


# ============================================================================
# Startup & Shutdown
# ============================================================================

@app.on_event("startup")
async def startup_event():
    """Initialize application on startup"""
    logger.info(f"Starting {settings.APP_NAME} v{settings.APP_VERSION}")
    
    # Validate configuration
    try:
        validate_settings()
        logger.info("Configuration validated successfully")
    except ValueError as e:
        logger.error(f"Configuration validation failed: {e}")
        raise
    
    # Ensure directories exist
    ensure_directories()
    logger.info("Required directories ensured")
    
    # Initialize components
    try:
        get_document_processor()
        logger.info("Document processor initialized")
        
        get_graph_builder()
        logger.info("Graph builder initialized")
        
        get_agent()
        logger.info("Agent initialized")
        
    except Exception as e:
        logger.error(f"Component initialization failed: {e}")
        raise
    
    logger.info("Application startup complete")


@app.on_event("shutdown")
async def shutdown_event():
    """Cleanup on shutdown"""
    logger.info("Shutting down application...")
    executor.shutdown(wait=True)
    logger.info("Application shutdown complete")


# ============================================================================
# Health Check
# ============================================================================

@app.get(
    "/health",
    response_model=HealthCheck,
    tags=["System"],
    summary="Health check endpoint"
)
async def health_check():
    """
    Check API health status and service availability
    """
    try:
        # Check services
        services = {
            "document_processor": True,
            "graph_builder": True,
            "agent": True,
            "vector_store": True
        }
        
        # Try to get components
        try:
            doc_processor = get_document_processor()
            services["document_processor"] = True
        except:
            services["document_processor"] = False
        
        try:
            graph_builder = get_graph_builder()
            services["graph_builder"] = True
        except:
            services["graph_builder"] = False
        
        try:
            agent = get_agent()
            services["agent"] = True
        except:
            services["agent"] = False
        
        # Determine overall health
        all_healthy = all(services.values())
        status_value = "healthy" if all_healthy else "degraded"
        
        return HealthCheck(
            status=status_value,
            version=settings.APP_VERSION,
            services=services,
            message="All systems operational" if all_healthy else "Some services degraded"
        )
        
    except Exception as e:
        logger.error(f"Health check failed: {e}")
        return HealthCheck(
            status="unhealthy",
            version=settings.APP_VERSION,
            services={},
            message=f"Health check failed: {str(e)}"
        )


# ============================================================================
# Document Upload & Processing
# ============================================================================

@app.post(
    "/documents/upload",
    response_model=DocumentUploadResponse,
    status_code=status.HTTP_201_CREATED,
    tags=["Documents"],
    summary="Upload and process document"
)
async def upload_document(
    file: UploadFile = File(...),
    background_tasks: BackgroundTasks = None
):
    """
    Upload a document for processing
    
    Supported formats: PDF, DOCX, TXT, MD, CSV, XLSX, HTML, XML
    
    The document will be:
    1. Parsed and extracted
    2. Split into chunks
    3. Embedded using AI
    4. Stored in vector database for RAG
    """
    try:
        # Validate file type
        file_extension = Path(file.filename).suffix.lower()
        if file_extension not in settings.SUPPORTED_EXTENSIONS:
            raise HTTPException(
                status_code=status.HTTP_400_BAD_REQUEST,
                detail=f"Unsupported file type: {file_extension}"
            )
        
        # Validate file size
        content = await file.read()
        file_size = len(content)
        max_size = settings.MAX_FILE_SIZE_MB * 1024 * 1024
        
        if file_size > max_size:
            raise HTTPException(
                status_code=status.HTTP_413_REQUEST_ENTITY_TOO_LARGE,
                detail=f"File too large. Maximum size: {settings.MAX_FILE_SIZE_MB}MB"
            )
        
        # Save file
        document_id = f"doc_{uuid.uuid4().hex[:12]}"
        file_path = Path(settings.UPLOAD_DIR) / f"{document_id}{file_extension}"
        
        with open(file_path, "wb") as f:
            f.write(content)
        
        logger.info(f"File uploaded: {file.filename} -> {document_id}")
        
        # Store metadata
        uploaded_documents[document_id] = {
            "filename": file.filename,
            "file_path": str(file_path),
            "file_size": file_size,
            "upload_timestamp": datetime.utcnow(),
            "status": ProcessingStatus.PENDING
        }
        
        # Process in background
        background_tasks.add_task(
            process_document_background,
            document_id,
            str(file_path)
        )
        
        return DocumentUploadResponse(
            document_id=document_id,
            filename=file.filename,
            file_size=file_size,
            status=ProcessingStatus.PROCESSING,
            message="Document uploaded successfully and queued for processing"
        )
        
    except HTTPException:
        raise
    except Exception as e:
        logger.error(f"Document upload failed: {e}")
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"Upload failed: {str(e)}"
        )


def process_document_background(document_id: str, file_path: str):
    """Background task to process document"""
    try:
        logger.info(f"Processing document: {document_id}")
        
        # Update status
        uploaded_documents[document_id]["status"] = ProcessingStatus.PROCESSING
        
        # Process document
        doc_processor = get_document_processor()
        document = doc_processor.process_document(file_path)
        
        # Update with processed document
        uploaded_documents[document_id].update({
            "status": ProcessingStatus.COMPLETED,
            "document": document,
            "num_chunks": len(document.chunks),
            "processing_completed": datetime.utcnow()
        })
        
        logger.info(f"Document processed successfully: {document_id}")
        
    except Exception as e:
        logger.error(f"Document processing failed: {e}")
        uploaded_documents[document_id]["status"] = ProcessingStatus.FAILED
        uploaded_documents[document_id]["error"] = str(e)


@app.get(
    "/documents/{document_id}",
    tags=["Documents"],
    summary="Get document status"
)
async def get_document_status(document_id: str):
    """
    Get processing status and metadata for a document
    """
    if document_id not in uploaded_documents:
        raise HTTPException(
            status_code=status.HTTP_404_NOT_FOUND,
            detail=f"Document not found: {document_id}"
        )
    
    doc_info = uploaded_documents[document_id]
    
    return {
        "document_id": document_id,
        "filename": doc_info["filename"],
        "file_size": doc_info["file_size"],
        "status": doc_info["status"],
        "upload_timestamp": doc_info["upload_timestamp"],
        "num_chunks": doc_info.get("num_chunks"),
        "error": doc_info.get("error")
    }


@app.get(
    "/documents",
    tags=["Documents"],
    summary="List all documents"
)
async def list_documents():
    """
    List all uploaded documents
    """
    documents = []
    for doc_id, doc_info in uploaded_documents.items():
        documents.append({
            "document_id": doc_id,
            "filename": doc_info["filename"],
            "status": doc_info["status"],
            "upload_timestamp": doc_info["upload_timestamp"]
        })
    
    return {
        "total": len(documents),
        "documents": documents
    }


# ============================================================================
# Query / RAG Endpoints
# ============================================================================

@app.post(
    "/query",
    response_model=QueryResponse,
    tags=["Query"],
    summary="Query documents using RAG"
)
async def query_documents(request: QueryRequest):
    """
    Query processed documents using semantic search (RAG)
    
    Returns relevant document chunks based on similarity to the query
    """
    try:
        start_time = datetime.utcnow()
        
        logger.info(f"Query request: {request.query[:100]}")
        
        # Get document processor
        doc_processor = get_document_processor()
        
        # Build filter for specific documents
        filter_dict = None
        if request.document_ids:
            filter_dict = {"document_id": {"$in": request.document_ids}}
        
        # Retrieve similar chunks
        results = doc_processor.retrieve_similar(
            query=request.query,
            top_k=request.top_k,
            filter_dict=filter_dict
        )
        
        # Filter by similarity threshold
        filtered_results = [
            r for r in results
            if r["similarity_score"] >= request.similarity_threshold
        ]
        
        # Calculate processing time
        processing_time = (datetime.utcnow() - start_time).total_seconds()
        
        # Format response
        from models import QueryResult
        query_results = [
            QueryResult(
                chunk_id=r["metadata"].get("chunk_id", "unknown"),
                document_id=r["metadata"].get("document_id", "unknown"),
                content=r["content"],
                similarity_score=r["similarity_score"],
                metadata=r["metadata"]
            )
            for r in filtered_results
        ]
        
        return QueryResponse(
            query=request.query,
            results=query_results,
            total_results=len(query_results),
            processing_time=processing_time
        )
        
    except Exception as e:
        logger.error(f"Query failed: {e}")
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"Query failed: {str(e)}"
        )


# ============================================================================
# Knowledge Graph Generation
# ============================================================================

@app.post(
    "/graphs/generate",
    response_model=GraphGenerationResponse,
    tags=["Graphs"],
    summary="Generate knowledge graph using AI agent"
)
async def generate_graph(
    request: GraphGenerationRequest,
    background_tasks: BackgroundTasks
):
    """
    Generate a knowledge graph from documents using AI agent
    
    The agent will:
    1. Retrieve relevant document chunks using RAG
    2. Extract entities and relationships using LLM
    3. Structure them into a knowledge graph
    4. Optionally export to Neo4j
    """
    try:
        # Generate task ID
        task_id = f"task_{uuid.uuid4().hex[:12]}"
        
        logger.info(f"Graph generation request: {task_id}")
        
        # Validate documents exist
        for doc_id in request.document_ids:
            if doc_id not in uploaded_documents:
                raise HTTPException(
                    status_code=status.HTTP_404_NOT_FOUND,
                    detail=f"Document not found: {doc_id}"
                )
            if uploaded_documents[doc_id]["status"] != ProcessingStatus.COMPLETED:
                raise HTTPException(
                    status_code=status.HTTP_400_BAD_REQUEST,
                    detail=f"Document not processed: {doc_id}"
                )
        
        # Create agent task
        task = AgentTask(
            task_id=task_id,
            task_type="generate_graph",
            input_data={
                "document_ids": request.document_ids,
                "query": request.query,
                "max_nodes": request.max_nodes,
                "node_types": [nt.value for nt in request.node_types] if request.node_types else None
            }
        )
        
        # Store task
        processing_tasks[task_id] = {
            "status": "processing",
            "created_at": datetime.utcnow()
        }
        
        # Execute in background
        background_tasks.add_task(
            execute_graph_generation,
            task_id,
            task
        )
        
        return GraphGenerationResponse(
            task_id=task_id,
            status="processing",
            graph=None,
            processing_time=None,
            message="Graph generation started. Check /graphs/status/{task_id} for progress."
        )
        
    except HTTPException:
        raise
    except Exception as e:
        logger.error(f"Graph generation request failed: {e}")
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"Request failed: {str(e)}"
        )


def execute_graph_generation(task_id: str, task: AgentTask):
    """Background task to execute graph generation"""
    try:
        logger.info(f"Executing graph generation: {task_id}")
        start_time = datetime.utcnow()
        
        # Get agent
        agent = get_agent()
        
        # Execute task
        response = agent.execute(task)
        
        processing_time = (datetime.utcnow() - start_time).total_seconds()
        
        # Store result
        processing_tasks[task_id] = {
            "status": "completed",
            "result": response,
            "processing_time": processing_time,
            "completed_at": datetime.utcnow()
        }
        
        logger.info(f"Graph generation completed: {task_id}")
        
    except Exception as e:
        logger.error(f"Graph generation failed: {e}")
        processing_tasks[task_id] = {
            "status": "failed",
            "error": str(e),
            "completed_at": datetime.utcnow()
        }


@app.get(
    "/graphs/status/{task_id}",
    tags=["Graphs"],
    summary="Get graph generation status"
)
async def get_graph_status(task_id: str):
    """
    Check status of graph generation task
    """
    if task_id not in processing_tasks:
        raise HTTPException(
            status_code=status.HTTP_404_NOT_FOUND,
            detail=f"Task not found: {task_id}"
        )
    
    return processing_tasks[task_id]


# ============================================================================
# Neo4j Export
# ============================================================================

@app.post(
    "/graphs/export/neo4j",
    response_model=Neo4jExportResponse,
    tags=["Graphs"],
    summary="Export graph to Neo4j"
)
async def export_graph_to_neo4j(request: Neo4jExportRequest):
    """
    Export knowledge graph to Neo4j database
    
    The graph will be imported with:
    - Nodes with all properties
    - Relationships with metadata
    - Optional uniqueness constraints
    """
    try:
        logger.info("Neo4j export request received")
        start_time = datetime.utcnow()
        
        # Get agent and use Neo4j tool
        agent_tools = get_agent().tools
        
        result = agent_tools.export_to_neo4j(
            graph_json=request.graph.model_dump_json(),
            clear_existing=request.clear_existing,
            create_constraints=request.create_constraints
        )
        
        processing_time = (datetime.utcnow() - start_time).total_seconds()
        
        return Neo4jExportResponse(
            success=True,
            nodes_created=len(request.graph.nodes),
            edges_created=len(request.graph.edges),
            processing_time=processing_time,
            message=result
        )
        
    except Exception as e:
        logger.error(f"Neo4j export failed: {e}")
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"Export failed: {str(e)}"
        )


# ============================================================================
# Statistics & Info
# ============================================================================

@app.get(
    "/stats",
    tags=["System"],
    summary="Get system statistics"
)
async def get_statistics():
    """
    Get system statistics and metrics
    """
    try:
        doc_processor = get_document_processor()
        vector_stats = doc_processor.get_document_stats()
        
        return {
            "documents": {
                "total_uploaded": len(uploaded_documents),
                "completed": sum(1 for d in uploaded_documents.values() 
                               if d["status"] == ProcessingStatus.COMPLETED),
                "processing": sum(1 for d in uploaded_documents.values() 
                                if d["status"] == ProcessingStatus.PROCESSING),
                "failed": sum(1 for d in uploaded_documents.values() 
                            if d["status"] == ProcessingStatus.FAILED)
            },
            "tasks": {
                "total": len(processing_tasks),
                "completed": sum(1 for t in processing_tasks.values() 
                               if t["status"] == "completed"),
                "processing": sum(1 for t in processing_tasks.values() 
                                if t["status"] == "processing"),
                "failed": sum(1 for t in processing_tasks.values() 
                            if t["status"] == "failed")
            },
            "vector_store": vector_stats,
            "config": {
                "llm_provider": settings.LLM_PROVIDER,
                "chunk_size": settings.CHUNK_SIZE,
                "max_file_size_mb": settings.MAX_FILE_SIZE_MB
            }
        }
        
    except Exception as e:
        logger.error(f"Stats failed: {e}")
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"Failed to get statistics: {str(e)}"
        )


# ============================================================================
# Main Entry Point
# ============================================================================

if __name__ == "__main__":
    uvicorn.run(
        "main:app",
        host=settings.API_HOST,
        port=settings.API_PORT,
        reload=settings.DEBUG,
        log_level=settings.LOG_LEVEL.lower()
    )
