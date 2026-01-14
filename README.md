

## **Overview**

This system provides a complete end-to-end pipeline for:
1. **Document Processing** - Parse PDF, DOCX, CSV, and other formats
2. **RAG (Retrieval Augmented Generation)** - Chunk, embed, and index documents
3. **AI Agent** - Intelligent agent with 3 specialized tools
4. **Knowledge Graph Extraction** - Use LLM to extract entities and relationships
5. **Neo4j Export** - Visualize graphs in Neo4j database

**Architecture: 5 Core Modules + Config + API**

```
├── config.py             # Centralized configuration
├── models.py             # Pydantic schemas & data models
├── document_processor.py # Document parsing, chunking, RAG
├── graph_builder.py      # LLM-based graph extraction
├── agent.py              # AI agent with 3 tools
├── main.py               # FastAPI REST API
├── requirements.txt      # Python dependencies
└── .env.example          # Configuration template
```

---

## **Features**

### **AI Agent with 3 Tools**

1. **`retrieve_documents`** - Semantic search through processed documents
2. **`build_knowledge_graph`** - Extract structured graphs using LLM
3. **`export_to_neo4j`** - Push graphs to Neo4j for visualization

### **Document Processing**

- **Supported Formats**: PDF, DOCX, TXT, MD, CSV, XLSX, HTML, XML
- **Intelligent Chunking**: Recursive text splitting with overlap
- **Vector Embeddings**: OpenAI or HuggingFace embeddings
- **Vector Storage**: ChromaDB or FAISS

### **RAG Pipeline**

- Document upload & automatic processing
- Semantic search with similarity scoring
- Context retrieval for graph generation
- Metadata filtering by document ID

### **Knowledge Graph Extraction**

- LLM-powered entity extraction (Claude or GPT-4)
- Relationship detection with confidence scores
- Hierarchical structure (5 levels)
- Node types: DECISION, VALUE, INSIGHT, AGGREGATED, KPI

### **Neo4j Integration**

- Automatic schema creation
- Constraint management
- Cypher script generation
- Direct database import

---

## **Architecture**

### **System Flow**

```
┌─────────────┐
│   Upload    │
│  Documents  │
└──────┬──────┘
       │
       v
┌─────────────────────────┐
│  Document Processor     │
│  • Parse files          │
│  • Chunk text          │
│  • Generate embeddings │
│  • Store in vector DB  │
└──────────┬──────────────┘
           │
           v
┌─────────────────────────┐
│      API Layer          │
│  /documents/upload      │
│  /query                 │
│  /graphs/generate       │
│  /graphs/export/neo4j   │
└──────────┬──────────────┘
           │
           v
┌─────────────────────────┐
│      AI Agent           │
│  Tool 1: Retrieval      │
│  Tool 2: Graph Builder  │
│  Tool 3: Neo4j Export   │
└──────────┬──────────────┘
           │
           v
┌─────────────────────────┐
│   Graph Builder         │
│  • LLM extraction       │
│  • Entity recognition   │
│  • Relationship mapping │
└──────────┬──────────────┘
           │
           v
┌─────────────────────────┐
│       Neo4j             │
│  Visualize & Query      │
└─────────────────────────┘
```

### **Component Responsibilities**

| Module | Responsibility | Key Technologies |
|--------|---------------|-----------------|
| **config.py** | Configuration management | Pydantic Settings |
| **models.py** | Data validation & schemas | Pydantic Models |
| **document_processor.py** | Document parsing & RAG | LangChain, ChromaDB |
| **graph_builder.py** | LLM-based extraction | Claude/GPT-4 |
| **agent.py** | Orchestration & tools | LangChain Agents |
| **main.py** | REST API endpoints | FastAPI |

---

## **Quick Start**

### **Prerequisites**

- Python 3.9+
- Neo4j Database (local or cloud)
- API keys for Anthropic or OpenAI

### **1. Installation**

```bash
# Clone or create project directory
mkdir kg_system
cd kg_system

# Install dependencies
pip install -r requirements.txt
```

### **2. Configuration**

```bash
# Copy environment template
cp .env.example .env

# Edit .env and add your keys
nano .env
```

**Required Configuration:**
```env
# Choose your LLM provider
LLM_PROVIDER=anthropic

# Add your API key
ANTHROPIC_API_KEY=your_key_here
# OR
OPENAI_API_KEY=your_key_here

# Configure Neo4j
NEO4J_URI=bolt://localhost:7687
NEO4J_USER=neo4j
NEO4J_PASSWORD=your_password
```

### **3. Start the API**

```bash
python main.py
```

**The API will start at:** `http://localhost:8000`

**Interactive docs:** `http://localhost:8000/docs`

---

## **API Usage**

### **1. Upload Documents**

```bash
curl -X POST "http://localhost:8000/documents/upload" \
  -F "file=@your_document.pdf"
```

**Response:**
```json
{
  "document_id": "doc_abc123",
  "filename": "your_document.pdf",
  "file_size": 1024000,
  "status": "processing",
  "message": "Document uploaded successfully"
}
```

### **2. Query Documents (RAG)**

```bash
curl -X POST "http://localhost:8000/query" \
  -H "Content-Type: application/json" \
  -d '{
    "query": "What are the main congestion indicators?",
    "top_k": 5
  }'
```

**Response:**
```json
{
  "query": "What are the main congestion indicators?",
  "results": [
    {
      "chunk_id": "doc_abc123_chunk_0",
      "document_id": "doc_abc123",
      "content": "Relevant text about congestion...",
      "similarity_score": 0.92
    }
  ],
  "total_results": 5,
  "processing_time": 0.25
}
```

### **3. Generate Knowledge Graph**

```bash
curl -X POST "http://localhost:8000/graphs/generate" \
  -H "Content-Type: application/json" \
  -d '{
    "document_ids": ["doc_abc123"],
    "query": "Extract congestion management hierarchy",
    "max_nodes": 50
  }'
```

**Response:**
```json
{
  "task_id": "task_xyz789",
  "status": "processing",
  "message": "Graph generation started"
}
```

**Check Status:**
```bash
curl "http://localhost:8000/graphs/status/task_xyz789"
```

### **4. Export to Neo4j**

```bash
curl -X POST "http://localhost:8000/graphs/export/neo4j" \
  -H "Content-Type: application/json" \
  -d '{
    "graph": {
      "nodes": [...],
      "edges": [...]
    },
    "clear_existing": false
  }'
```

---

## **API Endpoints**

### **System**

| Endpoint | Method | Description |
|----------|--------|-------------|
| `/health` | GET | Health check & service status |
| `/stats` | GET | System statistics & metrics |

### **Documents**

| Endpoint | Method | Description |
|----------|--------|-------------|
| `/documents/upload` | POST | Upload & process document |
| `/documents/{id}` | GET | Get document status |
| `/documents` | GET | List all documents |

### **Query (RAG)**

| Endpoint | Method | Description |
|----------|--------|-------------|
| `/query` | POST | Semantic search through documents |

### **Graphs**

| Endpoint | Method | Description |
|----------|--------|-------------|
| `/graphs/generate` | POST | Generate graph using agent |
| `/graphs/status/{task_id}` | GET | Check generation status |
| `/graphs/export/neo4j` | POST | Export graph to Neo4j |

---

## **Agent Workflow**

The AI agent orchestrates the complete pipeline:

### **Example: Generate Graph from Documents**

**User Request:**
```json
{
  "document_ids": ["doc_123", "doc_456"],
  "query": "Extract network planning hierarchy"
}
```

**Agent Steps:**

1. **Tool: retrieve_documents**
   - Searches documents for relevant context
   - Returns top-k chunks about network planning

2. **Tool: build_knowledge_graph**
   - Sends retrieved context to LLM
   - LLM extracts entities and relationships
   - Returns structured graph

3. **Tool: export_to_neo4j**
   - Generates Cypher script
   - Imports to Neo4j database
   - Returns confirmation

**Result:**
- Structured knowledge graph
- Stored in Neo4j
- Ready for visualization

---

## **Modular Design**

### **Easy to Extend**

#### **Add New Document Parser**

```python
# In document_processor.py
from langchain_community.document_loaders import YourNewLoader

LOADER_MAPPING = {
    '.pdf': PyPDFLoader,
    '.your_format': YourNewLoader  # Add here
}
```

#### **Add New LLM Provider**

```python
# In config.py
LLM_PROVIDER: str = "your_provider"

# In graph_builder.py
if llm_config['provider'] == 'your_provider':
    return YourLLMClass(...)
```

#### **Add New Agent Tool**

```python
# In agent.py
def your_new_tool(self, param1: str) -> str:
    """Your tool logic"""
    return result

# Register in get_tools()
tools.append(StructuredTool.from_function(...))
```

---

## **Knowledge Graph Schema**

### **Node Types**

| Type | Level | Description |
|------|-------|-------------|
| **DECISION** | 1 | Executive decisions |
| **VALUE** | 2 | Strategic value streams |
| **INSIGHT** | 3 | Domain insights |
| **AGGREGATED** | 4 | Aggregated metrics |
| **KPI** | 5 | Raw measurements |

### **Relationship Types**

- **OWNS_VALUE_STREAM** - Ownership
- **ANALYZES** - Analysis relationship
- **CALCULATED_FROM** - Derivation
- **AGGREGATES** - Aggregation
- **CAUSES** - Causation
- **DEGRADES** - Negative impact
- **CORRELATES** - Statistical correlation
- And more...

### **Example Graph Structure**

```
VP_RAN_PLANNING (DECISION)
    │
    ├─[OWNS_VALUE_STREAM]→ CONGESTION_RELIEF (VALUE)
    │                           │
    │                           ├─[ANALYZES]→ SITES_WITH_CONGESTION (INSIGHT)
    │                                              │
    │                                              ├─[EVALUATED_BY]→ SITE_PRB_UTIL (AGGREGATED)
    │                                              │                      │
    │                                              │                      └─[AGGREGATES]→ PRB_UTIL (KPI)
    │                                              │
    │                                              └─[EVALUATED_BY]→ SITE_THROUGHPUT (AGGREGATED)
```

---

## **Performance & Scalability**

### **Optimizations**

- **Background Processing**: Document processing runs async
- **Batch Processing**: Multiple documents processed in parallel
- **Caching**: Embeddings and results cached
- **Connection Pooling**: Efficient database connections

### **Scaling Guidelines**

#### **For More Documents**

```env
# Increase workers
MAX_WORKERS=8

# Use distributed vector store
VECTOR_STORE_TYPE=pinecone  # or weaviate
```

#### **For Larger Documents**

```env
# Adjust chunk size
CHUNK_SIZE=1500
CHUNK_OVERLAP=300

# Increase batch size
BATCH_SIZE=20
```

#### **For Production**

- Deploy with Gunicorn/Uvicorn workers
- Use Redis for caching
- PostgreSQL for document metadata
- Separate vector store instance
- Load balancer for API

---

## **Troubleshooting**

### **Common Issues**

#### **"Module not found" errors**

```bash
pip install -r requirements.txt
```

#### **"Neo4j connection failed"**

```bash
# Check Neo4j is running
neo4j status

# Verify credentials in .env
NEO4J_PASSWORD=your_actual_password
```

#### **"API key not found"**

```bash
# Make sure .env exists and has keys
cat .env | grep API_KEY
```

#### **"Out of memory" during processing**

```env
# Reduce chunk size
CHUNK_SIZE=500

# Reduce batch size
BATCH_SIZE=5
```

---

## **Examples**

### **Python Client**

```python
import requests

# Upload document
with open("document.pdf", "rb") as f:
    response = requests.post(
        "http://localhost:8000/documents/upload",
        files={"file": f}
    )
    doc_id = response.json()["document_id"]

# Wait for processing (check status)
status = requests.get(
    f"http://localhost:8000/documents/{doc_id}"
).json()

# Generate graph
response = requests.post(
    "http://localhost:8000/graphs/generate",
    json={
        "document_ids": [doc_id],
        "query": "Extract key entities",
        "max_nodes": 50
    }
)
task_id = response.json()["task_id"]

# Check result
result = requests.get(
    f"http://localhost:8000/graphs/status/{task_id}"
).json()
```

### **JavaScript Client**

```javascript
// Upload document
const formData = new FormData();
formData.append('file', fileInput.files[0]);

const uploadResponse = await fetch(
    'http://localhost:8000/documents/upload',
    { method: 'POST', body: formData }
);
const { document_id } = await uploadResponse.json();

// Generate graph
const graphResponse = await fetch(
    'http://localhost:8000/graphs/generate',
    {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
            document_ids: [document_id],
            max_nodes: 50
        })
    }
);
```

---

## **Security**

### **Best Practices**

1. **API Keys**: Never commit .env to version control
2. **CORS**: Configure allowed origins in production
3. **Rate Limiting**: Add rate limiting middleware
4. **Authentication**: Add JWT auth for production
5. **Input Validation**: All inputs validated via Pydantic

### **Production Checklist**

- [ ] Change all default passwords
- [ ] Use environment variables for secrets
- [ ] Enable HTTPS
- [ ] Add authentication middleware
- [ ] Configure CORS properly
- [ ] Add rate limiting
- [ ] Set up monitoring
- [ ] Enable logging

---

## **Deployment**

### **Docker (Recommended)**

```dockerfile
FROM python:3.11-slim

WORKDIR /app
COPY requirements.txt .
RUN pip install -r requirements.txt

COPY . .

CMD ["python", "main.py"]
```

```bash
docker build -t kg-system .
docker run -p 8000:8000 --env-file .env kg-system
```

### **Production Deployment**

```bash
# With Gunicorn
gunicorn main:app \
    --workers 4 \
    --worker-class uvicorn.workers.UvicornWorker \
    --bind 0.0.0.0:8000

# With systemd
sudo systemctl start kg-system
sudo systemctl enable kg-system
```

---

## **Testing**

```bash
# Install test dependencies
pip install pytest pytest-asyncio httpx

# Run tests
pytest tests/ -v

# With coverage
pytest --cov=. --cov-report=html
```

---

## **License**

MIT License - Feel free to use in your projects!

---

## **Contributing**

1. Fork the repository
2. Create a feature branch
3. Make your changes
4. Add tests
5. Submit a pull request

---

## **Support**

- **Documentation**: `http://localhost:8000/docs`
- **Issues**: Create GitHub issue
- **Email**: support@example.com

---

## **Summary**

**This system provides:**

✅ **Complete RAG Pipeline** - Document processing with chunking and embeddings  
✅ **AI Agent with 3 Tools** - Intelligent orchestration  
✅ **LLM Graph Extraction** - Claude/GPT-4 powered  
✅ **Neo4j Integration** - Direct database export  
✅ **REST API** - FastAPI with auto-docs  
✅ **Modular & Scalable** - Easy to extend and deploy  
✅ **Production-Ready** - Error handling, logging, async processing  

**Ready to generate knowledge graphs from your documents!**
