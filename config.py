"""
Configuration Management
Centralized configuration for the Knowledge Graph Generation System
"""

from pydantic_settings import BaseSettings
from typing import Optional
import os


class Settings(BaseSettings):
    """Application settings with environment variable support"""
    
    # ============================================================================
    # API Configuration
    # ============================================================================
    APP_NAME: str = "Knowledge Graph Generator API"
    APP_VERSION: str = "1.0.0"
    API_HOST: str = "0.0.0.0"
    API_PORT: int = 8000
    DEBUG: bool = True
    
    # ============================================================================
    # LLM Configuration - OpenAI Only
    # ============================================================================
    OPENAI_API_KEY: Optional[str] = None
    OPENAI_MODEL: str = "gpt-4-turbo-preview"
    
    LLM_TEMPERATURE: float = 0.1
    LLM_MAX_TOKENS: int = 4096
    
    # ============================================================================
    # RAG Configuration
    # ============================================================================
    CHUNK_SIZE: int = 1000
    CHUNK_OVERLAP: int = 200
    
    # Embedding model
    EMBEDDING_MODEL: str = "text-embedding-3-small"  # OpenAI
    EMBEDDING_DIMENSION: int = 1536
    
    # Vector store
    VECTOR_STORE_TYPE: str = "chroma"  # Options: "chroma", "faiss", "pinecone"
    VECTOR_STORE_PATH: str = "./data/vector_store"
    
    # Retrieval
    TOP_K_RETRIEVAL: int = 5
    SIMILARITY_THRESHOLD: float = 0.7
    
    # ============================================================================
    # Document Processing
    # ============================================================================
    UPLOAD_DIR: str = "./data/uploads"
    PROCESSED_DIR: str = "./data/processed"
    
    # Supported file types
    SUPPORTED_EXTENSIONS: list = [
        ".pdf", ".docx", ".txt", ".md", ".csv", ".xlsx", 
        ".json", ".html", ".xml"
    ]
    
    MAX_FILE_SIZE_MB: int = 50
    
    # ============================================================================
    # Neo4j Configuration
    # ============================================================================
    NEO4J_URI: str = "bolt://localhost:7687"
    NEO4J_USER: str = "neo4j"
    NEO4J_PASSWORD: str = "password"
    NEO4J_DATABASE: str = "neo4j"
    
    # ============================================================================
    # Agent Configuration
    # ============================================================================
    AGENT_MAX_ITERATIONS: int = 10
    AGENT_VERBOSE: bool = True
    
    # Tool configuration
    ENABLE_RETRIEVAL_TOOL: bool = True
    ENABLE_GRAPH_BUILDER_TOOL: bool = True
    ENABLE_NEO4J_TOOL: bool = True
    
    # ============================================================================
    # Graph Generation Configuration
    # ============================================================================
    # Node types to extract
    NODE_TYPES: list = [
        "DECISION", "VALUE", "INSIGHT", "AGGREGATED", "KPI"
    ]
    
    # Relationship types to extract
    RELATIONSHIP_TYPES: list = [
        "RELATES", "OWNS_VALUE_STREAM", "ANALYZES", "CALCULATED_FROM",
        "EVALUATED_BY", "AGGREGATES", "INCORPORATES", "CAUSES",
        "DEGRADES", "TRIGGERS", "CORRELATES", "INVERSELY_CORRELATES",
        "POSITIVELY_CORRELATES", "DETERMINES_RATE", "CONTRIBUTES_TO"
    ]
    
    # Graph extraction prompt template
    GRAPH_EXTRACTION_SYSTEM_PROMPT: str = """You are an expert at extracting structured knowledge graphs from documents.

Your task is to analyze the provided text and extract:
1. Entities (nodes) with types: DECISION, VALUE, INSIGHT, AGGREGATED, KPI
2. Relationships (edges) between entities with specific types and properties

For each entity, extract:
- id: Unique identifier (use snake_case)
- key: Human-readable label
- type: One of the allowed node types
- description: Brief explanation
- level: Hierarchical level (1-5)
- Additional domain-specific properties

For each relationship, extract:
- source: Source entity id
- target: Target entity id
- relation: Relationship type
- score: Confidence score (0-1)
- weight: Relationship strength (0-1)
- description: Explanation of the relationship

Return valid JSON with 'nodes' and 'edges' arrays."""

    # ============================================================================
    # Logging Configuration
    # ============================================================================
    LOG_LEVEL: str = "INFO"
    LOG_FILE: str = "./logs/app.log"
    LOG_FORMAT: str = "%(asctime)s - %(name)s - %(levelname)s - %(message)s"
    
    # ============================================================================
    # Performance Configuration
    # ============================================================================
    BATCH_SIZE: int = 10
    MAX_WORKERS: int = 4
    CACHE_ENABLED: bool = True
    CACHE_TTL: int = 3600  # seconds
    
    class Config:
        env_file = ".env"
        env_file_encoding = "utf-8"
        case_sensitive = True


# ============================================================================
# Singleton Settings Instance
# ============================================================================

settings = Settings()


# ============================================================================
# Helper Functions
# ============================================================================

def get_llm_config():
    """Get LLM configuration for OpenAI"""
    return {
        "provider": "openai",
        "api_key": settings.OPENAI_API_KEY,
        "model": settings.OPENAI_MODEL,
        "temperature": settings.LLM_TEMPERATURE,
        "max_tokens": settings.LLM_MAX_TOKENS
    }


def ensure_directories():
    """Create necessary directories if they don't exist"""
    directories = [
        settings.UPLOAD_DIR,
        settings.PROCESSED_DIR,
        settings.VECTOR_STORE_PATH,
        os.path.dirname(settings.LOG_FILE)
    ]
    
    for directory in directories:
        os.makedirs(directory, exist_ok=True)


def validate_settings():
    """Validate critical settings"""
    errors = []
    
    # Check OpenAI API key
    if not settings.OPENAI_API_KEY:
        errors.append("OPENAI_API_KEY is required")
    
    # Check Neo4j configuration
    if not settings.NEO4J_PASSWORD or settings.NEO4J_PASSWORD == "password":
        errors.append("Please set a secure NEO4J_PASSWORD")
    
    if errors:
        raise ValueError(f"Configuration errors:\n" + "\n".join(f"  - {e}" for e in errors))
    
    return True


# ============================================================================
# Initialize on import
# ============================================================================

ensure_directories()
