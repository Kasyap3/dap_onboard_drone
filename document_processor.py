"""
Document Processing Module
Handles document parsing, chunking, embedding, and vector storage for RAG
"""

import os
import uuid
import hashlib
from typing import List, Dict, Optional, Any
from pathlib import Path
import logging

# Document loaders
from langchain_community.document_loaders import (
    PyPDFLoader,
    Docx2txtLoader,
    TextLoader,
    CSVLoader,
    UnstructuredHTMLLoader,
    UnstructuredMarkdownLoader,
    UnstructuredExcelLoader,
)

# Text splitters
from langchain.text_splitter import (
    RecursiveCharacterTextSplitter,
    TokenTextSplitter,
)

# Embeddings
from langchain_openai import OpenAIEmbeddings
from langchain_community.embeddings import HuggingFaceEmbeddings

# Vector stores
from langchain_community.vectorstores import Chroma, FAISS

from config import settings
from models import (
    Document, DocumentChunk, DocumentMetadata,
    ProcessingStatus
)

logger = logging.getLogger(__name__)


# ============================================================================
# Document Loaders Registry
# ============================================================================

LOADER_MAPPING = {
    '.pdf': PyPDFLoader,
    '.docx': Docx2txtLoader,
    '.txt': TextLoader,
    '.md': UnstructuredMarkdownLoader,
    '.csv': CSVLoader,
    '.xlsx': UnstructuredExcelLoader,
    '.html': UnstructuredHTMLLoader,
}


# ============================================================================
# Document Processor Class
# ============================================================================

class DocumentProcessor:
    """
    Handles document loading, parsing, chunking, and embedding
    """
    
    def __init__(self):
        """Initialize document processor"""
        self.embeddings = self._initialize_embeddings()
        self.text_splitter = self._initialize_text_splitter()
        self.vector_store = self._initialize_vector_store()
        
        logger.info("DocumentProcessor initialized")
    
    def _initialize_embeddings(self):
        """Initialize embedding model"""
        try:
            # Use OpenAI embeddings by default
            return OpenAIEmbeddings(
                model=settings.EMBEDDING_MODEL,
                openai_api_key=settings.OPENAI_API_KEY
            )
        except Exception as e:
            logger.warning(f"Failed to initialize OpenAI embeddings: {e}")
            logger.info("Falling back to HuggingFace embeddings")
            
            # Fallback to HuggingFace embeddings (local, no API key needed)
            return HuggingFaceEmbeddings(
                model_name="sentence-transformers/all-MiniLM-L6-v2"
            )
    
    def _initialize_text_splitter(self):
        """Initialize text splitter for chunking"""
        return RecursiveCharacterTextSplitter(
            chunk_size=settings.CHUNK_SIZE,
            chunk_overlap=settings.CHUNK_OVERLAP,
            length_function=len,
            separators=["\n\n", "\n", ". ", " ", ""]
        )
    
    def _initialize_vector_store(self):
        """Initialize vector store"""
        if settings.VECTOR_STORE_TYPE == "chroma":
            return Chroma(
                persist_directory=settings.VECTOR_STORE_PATH,
                embedding_function=self.embeddings
            )
        elif settings.VECTOR_STORE_TYPE == "faiss":
            # FAISS requires initial documents, will be loaded later
            return None
        else:
            raise ValueError(f"Unsupported vector store: {settings.VECTOR_STORE_TYPE}")
    
    # ========================================================================
    # Document Loading
    # ========================================================================
    
    def load_document(self, file_path: str) -> Document:
        """
        Load and parse document from file
        
        Args:
            file_path: Path to document file
            
        Returns:
            Document object with content and metadata
        """
        try:
            # Generate document ID
            document_id = self._generate_document_id(file_path)
            
            # Get file metadata
            file_stat = os.stat(file_path)
            file_extension = Path(file_path).suffix.lower()
            
            # Select appropriate loader
            loader_class = LOADER_MAPPING.get(file_extension)
            if not loader_class:
                raise ValueError(f"Unsupported file type: {file_extension}")
            
            # Load document
            logger.info(f"Loading document: {file_path}")
            loader = loader_class(file_path)
            pages = loader.load()
            
            # Combine pages into single content
            content = "\n\n".join([page.page_content for page in pages])
            
            # Create metadata
            metadata = DocumentMetadata(
                filename=Path(file_path).name,
                file_type=file_extension,
                file_size=file_stat.st_size,
                processing_status=ProcessingStatus.COMPLETED
            )
            
            # Create document
            document = Document(
                document_id=document_id,
                content=content,
                metadata=metadata,
                chunks=[]
            )
            
            logger.info(f"Document loaded successfully: {document_id}")
            return document
            
        except Exception as e:
            logger.error(f"Error loading document: {e}")
            raise
    
    # ========================================================================
    # Text Chunking
    # ========================================================================
    
    def chunk_document(self, document: Document) -> List[DocumentChunk]:
        """
        Split document into chunks
        
        Args:
            document: Document to chunk
            
        Returns:
            List of document chunks
        """
        try:
            logger.info(f"Chunking document: {document.document_id}")
            
            # Split text
            text_chunks = self.text_splitter.split_text(document.content)
            
            # Create chunk objects
            chunks = []
            for i, chunk_text in enumerate(text_chunks):
                chunk = DocumentChunk(
                    chunk_id=f"{document.document_id}_chunk_{i}",
                    document_id=document.document_id,
                    content=chunk_text,
                    chunk_index=i,
                    metadata={
                        "filename": document.metadata.filename,
                        "file_type": document.metadata.file_type
                    }
                )
                chunks.append(chunk)
            
            # Update document
            document.chunks = chunks
            document.metadata.num_chunks = len(chunks)
            
            logger.info(f"Created {len(chunks)} chunks for document {document.document_id}")
            return chunks
            
        except Exception as e:
            logger.error(f"Error chunking document: {e}")
            raise
    
    # ========================================================================
    # Embedding and Vector Storage
    # ========================================================================
    
    def embed_chunks(self, chunks: List[DocumentChunk]) -> List[DocumentChunk]:
        """
        Generate embeddings for chunks
        
        Args:
            chunks: List of document chunks
            
        Returns:
            Chunks with embeddings added
        """
        try:
            logger.info(f"Generating embeddings for {len(chunks)} chunks")
            
            # Extract texts
            texts = [chunk.content for chunk in chunks]
            
            # Generate embeddings in batches
            embeddings = self.embeddings.embed_documents(texts)
            
            # Add embeddings to chunks
            for chunk, embedding in zip(chunks, embeddings):
                chunk.embedding = embedding
            
            logger.info("Embeddings generated successfully")
            return chunks
            
        except Exception as e:
            logger.error(f"Error generating embeddings: {e}")
            raise
    
    def add_to_vector_store(self, chunks: List[DocumentChunk]) -> None:
        """
        Add chunks to vector store
        
        Args:
            chunks: List of chunks with embeddings
        """
        try:
            logger.info(f"Adding {len(chunks)} chunks to vector store")
            
            # Prepare texts and metadata
            texts = [chunk.content for chunk in chunks]
            metadatas = [
                {
                    "chunk_id": chunk.chunk_id,
                    "document_id": chunk.document_id,
                    "chunk_index": chunk.chunk_index,
                    **chunk.metadata
                }
                for chunk in chunks
            ]
            
            # Add to vector store
            if settings.VECTOR_STORE_TYPE == "chroma":
                self.vector_store.add_texts(
                    texts=texts,
                    metadatas=metadatas,
                    ids=[chunk.chunk_id for chunk in chunks]
                )
            elif settings.VECTOR_STORE_TYPE == "faiss":
                # Create new FAISS index or add to existing
                if self.vector_store is None:
                    self.vector_store = FAISS.from_texts(
                        texts=texts,
                        embedding=self.embeddings,
                        metadatas=metadatas
                    )
                else:
                    self.vector_store.add_texts(
                        texts=texts,
                        metadatas=metadatas
                    )
            
            logger.info("Chunks added to vector store successfully")
            
        except Exception as e:
            logger.error(f"Error adding to vector store: {e}")
            raise
    
    # ========================================================================
    # Retrieval
    # ========================================================================
    
    def retrieve_similar(
        self, 
        query: str, 
        top_k: int = None,
        filter_dict: Dict[str, Any] = None
    ) -> List[Dict[str, Any]]:
        """
        Retrieve similar chunks for query
        
        Args:
            query: Search query
            top_k: Number of results to return
            filter_dict: Metadata filters
            
        Returns:
            List of similar chunks with scores
        """
        try:
            if top_k is None:
                top_k = settings.TOP_K_RETRIEVAL
            
            logger.info(f"Retrieving {top_k} similar chunks for query: {query[:100]}")
            
            # Perform similarity search
            if settings.VECTOR_STORE_TYPE == "chroma":
                results = self.vector_store.similarity_search_with_score(
                    query=query,
                    k=top_k,
                    filter=filter_dict
                )
            else:
                results = self.vector_store.similarity_search_with_score(
                    query=query,
                    k=top_k
                )
            
            # Format results
            formatted_results = []
            for doc, score in results:
                formatted_results.append({
                    "content": doc.page_content,
                    "similarity_score": float(1 - score),  # Convert distance to similarity
                    "metadata": doc.metadata
                })
            
            logger.info(f"Retrieved {len(formatted_results)} results")
            return formatted_results
            
        except Exception as e:
            logger.error(f"Error retrieving similar chunks: {e}")
            raise
    
    # ========================================================================
    # Complete Processing Pipeline
    # ========================================================================
    
    def process_document(self, file_path: str) -> Document:
        """
        Complete document processing pipeline
        
        Args:
            file_path: Path to document file
            
        Returns:
            Processed document with chunks and embeddings
        """
        try:
            logger.info(f"Starting complete processing for: {file_path}")
            
            # Load document
            document = self.load_document(file_path)
            
            # Chunk document
            chunks = self.chunk_document(document)
            
            # Generate embeddings
            chunks_with_embeddings = self.embed_chunks(chunks)
            
            # Add to vector store
            self.add_to_vector_store(chunks_with_embeddings)
            
            logger.info(f"Document processing complete: {document.document_id}")
            return document
            
        except Exception as e:
            logger.error(f"Error in complete processing: {e}")
            raise
    
    def process_multiple_documents(self, file_paths: List[str]) -> List[Document]:
        """
        Process multiple documents
        
        Args:
            file_paths: List of file paths
            
        Returns:
            List of processed documents
        """
        documents = []
        
        for file_path in file_paths:
            try:
                document = self.process_document(file_path)
                documents.append(document)
            except Exception as e:
                logger.error(f"Failed to process {file_path}: {e}")
                # Continue with other documents
        
        logger.info(f"Processed {len(documents)}/{len(file_paths)} documents")
        return documents
    
    # ========================================================================
    # Helper Methods
    # ========================================================================
    
    def _generate_document_id(self, file_path: str) -> str:
        """Generate unique document ID from file path"""
        file_hash = hashlib.md5(file_path.encode()).hexdigest()[:8]
        return f"doc_{file_hash}_{uuid.uuid4().hex[:8]}"
    
    def get_document_stats(self) -> Dict[str, Any]:
        """Get statistics about processed documents"""
        try:
            if settings.VECTOR_STORE_TYPE == "chroma":
                collection = self.vector_store._collection
                return {
                    "total_chunks": collection.count(),
                    "vector_store_type": settings.VECTOR_STORE_TYPE
                }
            else:
                return {
                    "total_chunks": "N/A",
                    "vector_store_type": settings.VECTOR_STORE_TYPE
                }
        except Exception as e:
            logger.error(f"Error getting stats: {e}")
            return {"error": str(e)}
    
    def clear_vector_store(self) -> None:
        """Clear all documents from vector store"""
        try:
            logger.warning("Clearing vector store...")
            
            if settings.VECTOR_STORE_TYPE == "chroma":
                # Delete collection and recreate
                self.vector_store._client.delete_collection(
                    self.vector_store._collection.name
                )
                self.vector_store = self._initialize_vector_store()
            elif settings.VECTOR_STORE_TYPE == "faiss":
                self.vector_store = None
            
            logger.info("Vector store cleared")
            
        except Exception as e:
            logger.error(f"Error clearing vector store: {e}")
            raise


# ============================================================================
# Singleton Instance
# ============================================================================

_processor_instance = None


def get_document_processor() -> DocumentProcessor:
    """Get singleton document processor instance"""
    global _processor_instance
    if _processor_instance is None:
        _processor_instance = DocumentProcessor()
    return _processor_instance
