"""
Knowledge Graph Builder Module
Uses LLM to extract structured knowledge graphs from documents
"""

import json
import logging
from typing import List, Dict, Any, Optional
from datetime import datetime

from langchain_openai import ChatOpenAI
from langchain.prompts import ChatPromptTemplate
from langchain.output_parsers import PydanticOutputParser

from config import settings, get_llm_config
from models import KnowledgeGraph, GraphNode, GraphEdge, NodeType
from document_processor import get_document_processor

logger = logging.getLogger(__name__)


# ============================================================================
# Graph Extraction Prompts
# ============================================================================

GRAPH_EXTRACTION_TEMPLATE = """You are an expert knowledge graph extractor. Analyze the provided text and extract a structured knowledge graph.

**Your Task:**
1. Identify key entities (nodes) and their relationships (edges)
2. Classify nodes into these types: {node_types}
3. Determine hierarchical levels (1-5) where 1 is highest level
4. Extract relationships with confidence scores

**Input Context:**
{context}

**User Query (optional guidance):**
{query}

**Guidelines:**
- Extract {max_nodes} most important nodes maximum
- Each node must have: id, key (label), type, level, description
- Each edge must have: source, target, relation, score, weight
- Use specific, domain-appropriate relationship types
- Maintain hierarchy: DECISION (1) → VALUE (2) → INSIGHT (3) → AGGREGATED (4) → KPI (5)

**Output Format:**
Return a valid JSON object with this structure:
{{
  "nodes": [
    {{
      "id": "unique_id",
      "key": "Human Label",
      "type": "NODE_TYPE",
      "level": 1,
      "description": "Description",
      "value": null,
      "properties": {{}}
    }}
  ],
  "edges": [
    {{
      "source": "source_id",
      "target": "target_id",
      "relation": "RELATIONSHIP_TYPE",
      "score": 0.95,
      "weight": 0.85,
      "description": "Why this relationship exists",
      "properties": {{}}
    }}
  ],
  "metadata": {{
    "extraction_method": "llm",
    "timestamp": "{timestamp}"
  }}
}}

**Important:**
- IDs must be lowercase with underscores (e.g., "vp_ran_planning")
- Scores and weights should be between 0 and 1
- Only return the JSON object, no additional text"""


REFINEMENT_TEMPLATE = """You are refining an existing knowledge graph by adding more context from new information.

**Existing Graph:**
{existing_graph}

**New Context:**
{new_context}

**Task:**
1. Review the existing graph structure
2. Add new nodes and edges from the new context
3. Merge duplicates (same entity mentioned in both)
4. Update relationships and confidence scores
5. Maintain consistency with existing structure

**Guidelines:**
- Preserve all valuable information from existing graph
- Add new entities that provide additional insights
- Increase confidence scores for corroborated information
- Add new relationships discovered in new context
- Maintain hierarchical structure

Return the updated complete graph in the same JSON format as before."""


# ============================================================================
# Graph Builder Class
# ============================================================================

class GraphBuilder:
    """
    Builds knowledge graphs from documents using LLM extraction
    """
    
    def __init__(self):
        """Initialize graph builder with LLM"""
        self.llm = self._initialize_llm()
        self.doc_processor = get_document_processor()
        
        logger.info("GraphBuilder initialized")
    
    def _initialize_llm(self):
        """Initialize LLM with OpenAI"""
        llm_config = get_llm_config()
        
        return ChatOpenAI(
            model=llm_config['model'],
            openai_api_key=llm_config['api_key'],
            temperature=llm_config['temperature'],
            max_tokens=llm_config['max_tokens']
        )
    
    # ========================================================================
    # Graph Extraction
    # ========================================================================
    
    def extract_graph_from_text(
        self,
        text: str,
        query: Optional[str] = None,
        max_nodes: int = 50,
        node_types: Optional[List[NodeType]] = None
    ) -> KnowledgeGraph:
        """
        Extract knowledge graph from text using LLM
        
        Args:
            text: Input text to analyze
            query: Optional query to guide extraction
            max_nodes: Maximum number of nodes to extract
            node_types: Specific node types to focus on
            
        Returns:
            Extracted knowledge graph
        """
        try:
            logger.info(f"Extracting graph from text ({len(text)} chars)")
            
            # Prepare node types list
            if node_types is None:
                node_types = [nt.value for nt in NodeType]
            else:
                node_types = [nt.value if isinstance(nt, NodeType) else nt for nt in node_types]
            
            # Create prompt
            prompt = ChatPromptTemplate.from_template(GRAPH_EXTRACTION_TEMPLATE)
            
            # Format prompt
            formatted_prompt = prompt.format(
                context=text[:8000],  # Limit context length
                query=query or "Extract all relevant entities and relationships",
                node_types=", ".join(node_types),
                max_nodes=max_nodes,
                timestamp=datetime.utcnow().isoformat()
            )
            
            # Call LLM
            logger.info("Calling LLM for graph extraction...")
            response = self.llm.invoke(formatted_prompt)
            
            # Parse response
            graph_data = self._parse_llm_response(response.content)
            
            # Create graph object
            graph = self._create_graph_from_dict(graph_data)
            
            logger.info(f"Extracted graph with {len(graph.nodes)} nodes and {len(graph.edges)} edges")
            return graph
            
        except Exception as e:
            logger.error(f"Error extracting graph: {e}")
            raise
    
    def extract_graph_from_documents(
        self,
        document_ids: List[str],
        query: Optional[str] = None,
        max_nodes: int = 100
    ) -> KnowledgeGraph:
        """
        Extract knowledge graph from multiple documents using RAG
        
        Args:
            document_ids: List of document IDs to process
            query: Optional query to guide extraction
            max_nodes: Maximum total nodes
            
        Returns:
            Combined knowledge graph
        """
        try:
            logger.info(f"Extracting graph from {len(document_ids)} documents")
            
            # Retrieve relevant chunks using RAG
            if query:
                logger.info("Using query-based retrieval")
                results = self.doc_processor.retrieve_similar(
                    query=query,
                    top_k=settings.TOP_K_RETRIEVAL,
                    filter_dict={"document_id": {"$in": document_ids}} if document_ids else None
                )
                combined_text = "\n\n---\n\n".join([r["content"] for r in results])
            else:
                # If no query, retrieve documents directly
                # This would require document storage which we'll implement
                logger.info("No query provided, using full documents")
                combined_text = self._get_documents_text(document_ids)
            
            # Extract graph from combined text
            graph = self.extract_graph_from_text(
                text=combined_text,
                query=query,
                max_nodes=max_nodes
            )
            
            # Add document metadata
            graph.metadata["source_documents"] = document_ids
            graph.metadata["extraction_timestamp"] = datetime.utcnow().isoformat()
            
            return graph
            
        except Exception as e:
            logger.error(f"Error extracting graph from documents: {e}")
            raise
    
    def refine_graph(
        self,
        existing_graph: KnowledgeGraph,
        new_text: str
    ) -> KnowledgeGraph:
        """
        Refine existing graph with new information
        
        Args:
            existing_graph: Current knowledge graph
            new_text: New text to incorporate
            
        Returns:
            Refined knowledge graph
        """
        try:
            logger.info("Refining existing graph with new information")
            
            # Create refinement prompt
            prompt = ChatPromptTemplate.from_template(REFINEMENT_TEMPLATE)
            
            formatted_prompt = prompt.format(
                existing_graph=existing_graph.model_dump_json(indent=2),
                new_context=new_text[:8000]
            )
            
            # Call LLM
            response = self.llm.invoke(formatted_prompt)
            
            # Parse response
            graph_data = self._parse_llm_response(response.content)
            
            # Create refined graph
            refined_graph = self._create_graph_from_dict(graph_data)
            
            logger.info(f"Refined graph: {len(refined_graph.nodes)} nodes, {len(refined_graph.edges)} edges")
            return refined_graph
            
        except Exception as e:
            logger.error(f"Error refining graph: {e}")
            raise
    
    # ========================================================================
    # Graph Operations
    # ========================================================================
    
    def merge_graphs(self, graphs: List[KnowledgeGraph]) -> KnowledgeGraph:
        """
        Merge multiple knowledge graphs
        
        Args:
            graphs: List of graphs to merge
            
        Returns:
            Merged knowledge graph
        """
        try:
            logger.info(f"Merging {len(graphs)} graphs")
            
            merged_nodes = {}
            merged_edges = {}
            
            # Merge nodes
            for graph in graphs:
                for node in graph.nodes:
                    if node.id in merged_nodes:
                        # Node exists, merge properties
                        existing = merged_nodes[node.id]
                        # Keep higher confidence version
                        if hasattr(node, 'confidence') and hasattr(existing, 'confidence'):
                            if node.confidence > existing.confidence:
                                merged_nodes[node.id] = node
                    else:
                        merged_nodes[node.id] = node
            
            # Merge edges
            for graph in graphs:
                for edge in graph.edges:
                    edge_key = f"{edge.source}_{edge.target}_{edge.relation}"
                    if edge_key in merged_edges:
                        # Edge exists, update score (take maximum)
                        existing = merged_edges[edge_key]
                        existing.score = max(existing.score, edge.score)
                    else:
                        merged_edges[edge_key] = edge
            
            # Create merged graph
            merged_graph = KnowledgeGraph(
                nodes=list(merged_nodes.values()),
                edges=list(merged_edges.values()),
                metadata={
                    "merged_from": len(graphs),
                    "merge_timestamp": datetime.utcnow().isoformat()
                }
            )
            
            logger.info(f"Merged graph: {len(merged_graph.nodes)} nodes, {len(merged_graph.edges)} edges")
            return merged_graph
            
        except Exception as e:
            logger.error(f"Error merging graphs: {e}")
            raise
    
    def filter_graph(
        self,
        graph: KnowledgeGraph,
        min_score: float = 0.5,
        node_types: Optional[List[NodeType]] = None,
        max_nodes: Optional[int] = None
    ) -> KnowledgeGraph:
        """
        Filter graph based on criteria
        
        Args:
            graph: Input graph
            min_score: Minimum edge score threshold
            node_types: Keep only these node types
            max_nodes: Maximum nodes to keep
            
        Returns:
            Filtered graph
        """
        try:
            logger.info("Filtering graph")
            
            # Filter nodes by type
            filtered_nodes = graph.nodes
            if node_types:
                node_type_values = [nt.value if isinstance(nt, NodeType) else nt for nt in node_types]
                filtered_nodes = [n for n in filtered_nodes if n.type.value in node_type_values]
            
            # Limit number of nodes
            if max_nodes and len(filtered_nodes) > max_nodes:
                # Sort by some criteria (e.g., number of connections)
                # For now, just take first max_nodes
                filtered_nodes = filtered_nodes[:max_nodes]
            
            # Get filtered node IDs
            filtered_node_ids = {n.id for n in filtered_nodes}
            
            # Filter edges
            filtered_edges = [
                e for e in graph.edges
                if e.score >= min_score
                and e.source in filtered_node_ids
                and e.target in filtered_node_ids
            ]
            
            filtered_graph = KnowledgeGraph(
                nodes=filtered_nodes,
                edges=filtered_edges,
                metadata={
                    **graph.metadata,
                    "filtered": True,
                    "filter_criteria": {
                        "min_score": min_score,
                        "node_types": node_types,
                        "max_nodes": max_nodes
                    }
                }
            )
            
            logger.info(f"Filtered graph: {len(filtered_graph.nodes)} nodes, {len(filtered_graph.edges)} edges")
            return filtered_graph
            
        except Exception as e:
            logger.error(f"Error filtering graph: {e}")
            raise
    
    # ========================================================================
    # Helper Methods
    # ========================================================================
    
    def _parse_llm_response(self, response: str) -> Dict[str, Any]:
        """Parse LLM JSON response"""
        try:
            # Clean response (remove markdown code blocks if present)
            response = response.strip()
            if response.startswith("```json"):
                response = response[7:]
            if response.startswith("```"):
                response = response[3:]
            if response.endswith("```"):
                response = response[:-3]
            response = response.strip()
            
            # Parse JSON
            graph_data = json.loads(response)
            
            return graph_data
            
        except json.JSONDecodeError as e:
            logger.error(f"Failed to parse LLM response as JSON: {e}")
            logger.error(f"Response: {response[:500]}")
            raise ValueError(f"Invalid JSON response from LLM: {e}")
    
    def _create_graph_from_dict(self, graph_data: Dict[str, Any]) -> KnowledgeGraph:
        """Create KnowledgeGraph object from dictionary"""
        try:
            # Parse nodes
            nodes = [GraphNode(**node) for node in graph_data.get("nodes", [])]
            
            # Parse edges
            edges = [GraphEdge(**edge) for edge in graph_data.get("edges", [])]
            
            # Create graph
            graph = KnowledgeGraph(
                nodes=nodes,
                edges=edges,
                metadata=graph_data.get("metadata", {})
            )
            
            return graph
            
        except Exception as e:
            logger.error(f"Error creating graph from dict: {e}")
            raise
    
    def _get_documents_text(self, document_ids: List[str]) -> str:
        """
        Get combined text from documents
        This is a placeholder - in production, implement document storage
        """
        # For now, retrieve via vector store
        all_results = []
        for doc_id in document_ids:
            results = self.doc_processor.retrieve_similar(
                query="summary overview",  # Generic query
                top_k=10,
                filter_dict={"document_id": doc_id}
            )
            all_results.extend(results)
        
        return "\n\n---\n\n".join([r["content"] for r in all_results])


# ============================================================================
# Singleton Instance
# ============================================================================

_builder_instance = None


def get_graph_builder() -> GraphBuilder:
    """Get singleton graph builder instance"""
    global _builder_instance
    if _builder_instance is None:
        _builder_instance = GraphBuilder()
    return _builder_instance
