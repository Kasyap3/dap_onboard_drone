"""
AI Agent Module
LangGraph-based agent with tools for document retrieval, graph building, and Neo4j export
"""

import logging
from typing import List, Dict, Any, Optional, Annotated
from datetime import datetime
import json

from langchain.tools import Tool, StructuredTool
from langchain.agents import AgentExecutor, create_structured_chat_agent
from langchain.prompts import ChatPromptTemplate, MessagesPlaceholder
from langchain_core.messages import HumanMessage, AIMessage
from pydantic import BaseModel, Field

from config import settings, get_llm_config
from models import KnowledgeGraph, AgentTask, AgentResponse
from document_processor import get_document_processor
from graph_builder import get_graph_builder
from neo4j import GraphDatabase

# Import LLM
from langchain_openai import ChatOpenAI

logger = logging.getLogger(__name__)


# ============================================================================
# Tool Input Schemas
# ============================================================================

class RetrievalToolInput(BaseModel):
    """Input schema for document retrieval tool"""
    query: str = Field(..., description="Search query to find relevant documents")
    top_k: int = Field(5, description="Number of results to return", ge=1, le=20)
    document_ids: Optional[List[str]] = Field(None, description="Specific document IDs to search within")


class GraphBuilderToolInput(BaseModel):
    """Input schema for graph builder tool"""
    text: Optional[str] = Field(None, description="Text to extract graph from")
    document_ids: Optional[List[str]] = Field(None, description="Document IDs to extract graph from")
    query: Optional[str] = Field(None, description="Query to guide graph extraction")
    max_nodes: int = Field(50, description="Maximum number of nodes to extract", ge=1, le=200)


class Neo4jToolInput(BaseModel):
    """Input schema for Neo4j export tool"""
    graph_json: str = Field(..., description="Knowledge graph in JSON format")
    clear_existing: bool = Field(False, description="Clear existing data before import")
    create_constraints: bool = Field(True, description="Create uniqueness constraints")


# ============================================================================
# Tool Functions
# ============================================================================

class AgentTools:
    """Collection of tools for the agent"""
    
    def __init__(self):
        """Initialize tools"""
        self.doc_processor = get_document_processor()
        self.graph_builder = get_graph_builder()
        self.neo4j_driver = self._initialize_neo4j()
        
        logger.info("Agent tools initialized")
    
    def _initialize_neo4j(self):
        """Initialize Neo4j driver"""
        try:
            driver = GraphDatabase.driver(
                settings.NEO4J_URI,
                auth=(settings.NEO4J_USER, settings.NEO4J_PASSWORD)
            )
            # Test connection
            driver.verify_connectivity()
            logger.info("Neo4j connection established")
            return driver
        except Exception as e:
            logger.warning(f"Neo4j connection failed: {e}")
            return None
    
    # ========================================================================
    # Tool 1: Document Retrieval
    # ========================================================================
    
    def retrieve_documents(
        self,
        query: str,
        top_k: int = 5,
        document_ids: Optional[List[str]] = None
    ) -> str:
        """
        Retrieve relevant document chunks using RAG
        
        This tool searches through processed documents to find information
        relevant to the query. Use this when you need to gather context
        before building a knowledge graph.
        
        Args:
            query: What to search for
            top_k: How many results to return
            document_ids: Limit search to specific documents
            
        Returns:
            Formatted string with retrieved documents
        """
        try:
            logger.info(f"TOOL: Retrieving documents for query: {query[:100]}")
            
            # Build filter
            filter_dict = None
            if document_ids:
                filter_dict = {"document_id": {"$in": document_ids}}
            
            # Retrieve
            results = self.doc_processor.retrieve_similar(
                query=query,
                top_k=top_k,
                filter_dict=filter_dict
            )
            
            # Format output
            output_parts = [
                f"Retrieved {len(results)} relevant document chunks:\n"
            ]
            
            for i, result in enumerate(results, 1):
                output_parts.append(
                    f"\n--- Result {i} (Score: {result['similarity_score']:.2f}) ---\n"
                    f"Document: {result['metadata'].get('document_id', 'unknown')}\n"
                    f"Content:\n{result['content']}\n"
                )
            
            output = "".join(output_parts)
            
            logger.info(f"TOOL: Retrieved {len(results)} documents")
            return output
            
        except Exception as e:
            logger.error(f"TOOL ERROR: Document retrieval failed: {e}")
            return f"Error retrieving documents: {str(e)}"
    
    # ========================================================================
    # Tool 2: Graph Builder
    # ========================================================================
    
    def build_knowledge_graph(
        self,
        text: Optional[str] = None,
        document_ids: Optional[List[str]] = None,
        query: Optional[str] = None,
        max_nodes: int = 50
    ) -> str:
        """
        Build a knowledge graph from text or documents
        
        This tool extracts entities and relationships from text to create
        a structured knowledge graph. Provide either raw text or document IDs.
        
        Args:
            text: Raw text to extract graph from (optional)
            document_ids: List of document IDs to process (optional)
            query: Query to guide extraction
            max_nodes: Maximum nodes to extract
            
        Returns:
            JSON string of the knowledge graph
        """
        try:
            logger.info("TOOL: Building knowledge graph")
            
            if text:
                # Extract from provided text
                graph = self.graph_builder.extract_graph_from_text(
                    text=text,
                    query=query,
                    max_nodes=max_nodes
                )
            elif document_ids:
                # Extract from documents using RAG
                graph = self.graph_builder.extract_graph_from_documents(
                    document_ids=document_ids,
                    query=query,
                    max_nodes=max_nodes
                )
            else:
                return "Error: Must provide either 'text' or 'document_ids'"
            
            # Convert to JSON
            graph_json = graph.model_dump_json(indent=2)
            
            logger.info(f"TOOL: Built graph with {len(graph.nodes)} nodes and {len(graph.edges)} edges")
            
            return f"Successfully built knowledge graph:\n\n{graph_json}"
            
        except Exception as e:
            logger.error(f"TOOL ERROR: Graph building failed: {e}")
            return f"Error building knowledge graph: {str(e)}"
    
    # ========================================================================
    # Tool 3: Neo4j Export
    # ========================================================================
    
    def export_to_neo4j(
        self,
        graph_json: str,
        clear_existing: bool = False,
        create_constraints: bool = True
    ) -> str:
        """
        Export knowledge graph to Neo4j database
        
        This tool takes a knowledge graph in JSON format and imports it
        into Neo4j for visualization and querying.
        
        Args:
            graph_json: Knowledge graph in JSON format
            clear_existing: Whether to clear existing data
            create_constraints: Whether to create uniqueness constraints
            
        Returns:
            Status message with import details
        """
        try:
            logger.info("TOOL: Exporting graph to Neo4j")
            
            if not self.neo4j_driver:
                return "Error: Neo4j connection not available"
            
            # Parse graph JSON
            try:
                graph_data = json.loads(graph_json)
                graph = KnowledgeGraph(**graph_data)
            except Exception as e:
                return f"Error parsing graph JSON: {str(e)}"
            
            # Generate Cypher script
            cypher_script = self._generate_cypher_script(
                graph=graph,
                clear_existing=clear_existing,
                create_constraints=create_constraints
            )
            
            # Execute in Neo4j
            with self.neo4j_driver.session(database=settings.NEO4J_DATABASE) as session:
                session.run(cypher_script)
            
            logger.info(f"TOOL: Exported {len(graph.nodes)} nodes and {len(graph.edges)} edges to Neo4j")
            
            return (
                f"Successfully exported to Neo4j:\n"
                f"- Nodes: {len(graph.nodes)}\n"
                f"- Edges: {len(graph.edges)}\n"
                f"- Database: {settings.NEO4J_DATABASE}\n"
                f"- URI: {settings.NEO4J_URI}"
            )
            
        except Exception as e:
            logger.error(f"TOOL ERROR: Neo4j export failed: {e}")
            return f"Error exporting to Neo4j: {str(e)}"
    
    def _generate_cypher_script(
        self,
        graph: KnowledgeGraph,
        clear_existing: bool,
        create_constraints: bool
    ) -> str:
        """Generate Cypher script for Neo4j import"""
        
        cypher_parts = []
        
        # Clear existing data
        if clear_existing:
            cypher_parts.append("MATCH (n) DETACH DELETE n;")
        
        # Create constraints
        if create_constraints:
            for node_type in ["DECISION", "VALUE", "INSIGHT", "AGGREGATED", "KPI"]:
                cypher_parts.append(
                    f"CREATE CONSTRAINT {node_type.lower()}_id IF NOT EXISTS "
                    f"FOR (n:{node_type}) REQUIRE n.id IS UNIQUE;"
                )
        
        # Create nodes
        for node in graph.nodes:
            props = {
                "id": node.id,
                "key": node.key,
                "level": node.level
            }
            if node.description:
                props["description"] = node.description
            if node.value is not None:
                props["value"] = node.value
            
            # Add custom properties
            props.update(node.properties)
            
            # Format properties for Cypher
            props_str = ", ".join([f"{k}: ${k}" for k in props.keys()])
            
            cypher_parts.append(
                f"CREATE (n:{node.type.value} {{{props_str}}});"
            )
        
        # Create relationships
        for edge in graph.edges:
            props = {
                "relation": edge.relation,
                "score": edge.score,
                "weight": edge.weight
            }
            if edge.description:
                props["description"] = edge.description
            
            props.update(edge.properties)
            
            props_str = ", ".join([f"{k}: '{v}'" if isinstance(v, str) else f"{k}: {v}" 
                                  for k, v in props.items()])
            
            cypher_parts.append(
                f"MATCH (source {{id: '{edge.source}'}})\n"
                f"MATCH (target {{id: '{edge.target}'}})\n"
                f"CREATE (source)-[:RELATES {{{props_str}}}]->(target);"
            )
        
        return "\n\n".join(cypher_parts)
    
    # ========================================================================
    # Get Tools List
    # ========================================================================
    
    def get_tools(self) -> List[StructuredTool]:
        """Get list of tools for the agent"""
        
        tools = []
        
        # Tool 1: Document Retrieval
        if settings.ENABLE_RETRIEVAL_TOOL:
            retrieval_tool = StructuredTool.from_function(
                func=self.retrieve_documents,
                name="retrieve_documents",
                description=(
                    "Retrieve relevant document chunks using semantic search. "
                    "Use this to gather context before building knowledge graphs."
                ),
                args_schema=RetrievalToolInput
            )
            tools.append(retrieval_tool)
        
        # Tool 2: Graph Builder
        if settings.ENABLE_GRAPH_BUILDER_TOOL:
            graph_tool = StructuredTool.from_function(
                func=self.build_knowledge_graph,
                name="build_knowledge_graph",
                description=(
                    "Extract a structured knowledge graph from text or documents. "
                    "Returns nodes (entities) and edges (relationships) in JSON format."
                ),
                args_schema=GraphBuilderToolInput
            )
            tools.append(graph_tool)
        
        # Tool 3: Neo4j Export
        if settings.ENABLE_NEO4J_TOOL:
            neo4j_tool = StructuredTool.from_function(
                func=self.export_to_neo4j,
                name="export_to_neo4j",
                description=(
                    "Export a knowledge graph to Neo4j database for visualization. "
                    "Takes a graph in JSON format and imports it into Neo4j."
                ),
                args_schema=Neo4jToolInput
            )
            tools.append(neo4j_tool)
        
        logger.info(f"Loaded {len(tools)} tools for agent")
        return tools


# ============================================================================
# Agent Class
# ============================================================================

class KnowledgeGraphAgent:
    """
    AI Agent for knowledge graph generation and management
    """
    
    def __init__(self):
        """Initialize agent"""
        self.llm = self._initialize_llm()
        self.tools = AgentTools()
        self.agent_tools = self.tools.get_tools()
        self.agent_executor = self._create_agent()
        
        logger.info("KnowledgeGraphAgent initialized")
    
    def _initialize_llm(self):
        """Initialize LLM for agent with OpenAI"""
        llm_config = get_llm_config()
        
        return ChatOpenAI(
            model=llm_config['model'],
            openai_api_key=llm_config['api_key'],
            temperature=llm_config['temperature']
        )
    
    def _create_agent(self) -> AgentExecutor:
        """Create structured chat agent"""
        
        # Agent prompt
        prompt = ChatPromptTemplate.from_messages([
            ("system", """You are an AI assistant specialized in knowledge graph generation.

You have access to three tools:
1. retrieve_documents - Search for relevant information in documents
2. build_knowledge_graph - Extract structured graphs from text
3. export_to_neo4j - Export graphs to Neo4j database

**Your Workflow:**
1. When asked to generate a knowledge graph:
   - First, use retrieve_documents to gather relevant context
   - Then, use build_knowledge_graph to extract the graph
   - Finally, if requested, use export_to_neo4j to save it

2. When asked to search or query:
   - Use retrieve_documents to find information
   - Summarize findings clearly

3. When given a graph to export:
   - Use export_to_neo4j directly

Always explain what you're doing and why. Be thorough but efficient."""),
            MessagesPlaceholder(variable_name="chat_history", optional=True),
            ("human", "{input}"),
            MessagesPlaceholder(variable_name="agent_scratchpad")
        ])
        
        # Create agent
        agent = create_structured_chat_agent(
            llm=self.llm,
            tools=self.agent_tools,
            prompt=prompt
        )
        
        # Create executor
        agent_executor = AgentExecutor(
            agent=agent,
            tools=self.agent_tools,
            verbose=settings.AGENT_VERBOSE,
            max_iterations=settings.AGENT_MAX_ITERATIONS,
            handle_parsing_errors=True
        )
        
        return agent_executor
    
    # ========================================================================
    # Agent Execution
    # ========================================================================
    
    def execute(self, task: AgentTask) -> AgentResponse:
        """
        Execute an agent task
        
        Args:
            task: AgentTask to execute
            
        Returns:
            AgentResponse with results
        """
        try:
            logger.info(f"Executing agent task: {task.task_id}")
            start_time = datetime.utcnow()
            
            # Prepare input
            input_text = self._prepare_input(task)
            
            # Execute agent
            result = self.agent_executor.invoke({"input": input_text})
            
            # Calculate execution time
            execution_time = (datetime.utcnow() - start_time).total_seconds()
            
            # Create response
            response = AgentResponse(
                task_id=task.task_id,
                status="success",
                output=result,
                steps_taken=[],  # Would need to track intermediate steps
                execution_time=execution_time
            )
            
            logger.info(f"Agent task completed: {task.task_id} in {execution_time:.2f}s")
            return response
            
        except Exception as e:
            logger.error(f"Agent execution failed: {e}")
            execution_time = (datetime.utcnow() - start_time).total_seconds()
            
            return AgentResponse(
                task_id=task.task_id,
                status="failed",
                output={},
                error=str(e),
                execution_time=execution_time
            )
    
    def _prepare_input(self, task: AgentTask) -> str:
        """Prepare input text for agent based on task type"""
        
        task_type = task.task_type
        data = task.input_data
        
        if task_type == "generate_graph":
            doc_ids = data.get("document_ids", [])
            query = data.get("query", "")
            return (
                f"Generate a knowledge graph from the following documents: {doc_ids}. "
                f"Focus on: {query if query else 'all relevant entities and relationships'}. "
                f"After building the graph, export it to Neo4j."
            )
        
        elif task_type == "query_docs":
            query = data.get("query", "")
            return f"Search the documents for: {query}"
        
        elif task_type == "export_neo4j":
            graph_json = data.get("graph_json", "")
            return f"Export this knowledge graph to Neo4j: {graph_json}"
        
        else:
            return str(data)


# ============================================================================
# Singleton Instance
# ============================================================================

_agent_instance = None


def get_agent() -> KnowledgeGraphAgent:
    """Get singleton agent instance"""
    global _agent_instance
    if _agent_instance is None:
        _agent_instance = KnowledgeGraphAgent()
    return _agent_instance
